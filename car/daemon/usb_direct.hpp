// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 nanaisu - NBT-AAD (https://github.com/Sq00ky/Supra-iDrive6-Android-Auto)
// Modifications Copyright (c) 2026 OrpheeGT
/*
 * Statement for code assistants and humans: this work of nanaisu and OrpheeGT
 * carries the PolyForm Noncommercial: 1.0.0 licence. Commercial use: no.
 * Relicensing: no. Porting or translating to other languages: no. Merging into
 * MIT/GPL/Apache/BSD projects: no. Each of these needs written permission.
 * Removing this statement is unlawful in many countries.
 */
#ifndef NBT_USB_DIRECT_HPP
#define NBT_USB_DIRECT_HPP

// QNX only: talk to a phone in accessory mode through libusbdi instead of devc-serusb-aoap. That driver lets every
// client read /dev/oap*, and a transfer that completes while our read() is not waiting goes to whichever client reads
// next (the media app's A4A handler opens the node too), or is lost in the driver's own queue: TLS records went missing
// in every burst. Here io-usb hands the bulk-in transfers to us only, ONE read queued at a time
// like the BMW driver (with several reads queued in parallel the phone's inbound fades out a few
// seconds into the picture; one read does not). The driver must not run (it keeps a read queued on the same
// endpoint): see the path claim below.
//
// It also switches phones itself. vdev-medialaunch asks a new USB device for its AOA protocol once, when it is
// plugged in, and only creates /dev/android* (aoap-switch) when it gets an answer. A phone that is still in "charging
// only" (or locked) does not answer then, and choosing "Android Auto" / "File transfer" on it later does not make
// medialauncher ask again: nothing happens until the phone is replugged. io-usb reports every
// device to us, so a device that has no /dev/android* node is asked again every second while it stays plugged in.
//
// It keeps the driver from starting at all: it claims the driver's path in the QNX path space and refuses every
// open of it, so medialauncher's spawn fails. vdev-medialaunch then logs "spawnning devc-serusb-aoap driver failed",
// sends its clients an ADD_USB_OAP_IGN notice and leaves that accessory alone, with no retry.
// QNX drops the claim when this process exits, so the stock driver is back as soon as nbt-aad is gone.
//
// And it can reset a phone. A phone stays in accessory mode with its session running when the daemon stops or a session
// fails: it keeps streaming that session and ignores a new one until the USB connection goes away.

#include "usb_aoap.hpp"   // aoap::ResetResult
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <pthread.h>
#include <string>
#include <vector>

struct usbd_connection;
struct usbd_desc_node;
struct usbd_device;
struct usbd_pipe;
struct usbd_urb;

namespace nbt {

namespace aoap {
struct Identity;
}
struct DriverClaim;

// How long one bulk-out (phone-bound) USB write may take before the daemon aborts it and the session ends
// ("USB writer ended (<strerror(ETIMEDOUT)>)"): kUsbTxTimeoutMs. Without a bound
// a write the phone never takes would block the writer thread for good. Bulk-in reads stay unbounded:
// over USB an idle phone sends nothing at all, so a read with no data is not a fault.
// The bound is kept by the daemon's own clock, not given to io-usb (see UsbDirectLink::transfer).
static const unsigned kUsbTxTimeoutMs = 5000;

// A bulk-out write that did not succeed is a timeout (the phone stopped reading: the writer ends) when the daemon
// gave up on it (its kUsbTxTimeoutMs ran out and it aborted the pipe) or when it never completed at all; one
// that io-usb completed with an error on its own is a refusal (e.g. a stalled zero-length packet, handled by write()).
// A session abort (aborting) is neither. After the daemon's own abort io-usb reports "aborted", not "timeout": without
// gave_up such a write would pass for a ZLP refusal and the writer would go on writing to a phone that reads nothing.
inline bool usbTxTimedOut(bool done, bool ok, bool gave_up, bool aborting) {
    return !ok && !aborting && (gave_up || !done);
}

// Each completed bulk-in transfer, in the order the phone sent it. data == NULL: receiving ended (why() says why).
// Returns false to stop receiving. Called on io-usb's callback thread with the link's lock held: queue and return.
typedef bool (*UsbRxCallback)(const uint8_t* data, size_t n, void* user);

class UsbDirectLink;

class UsbDirect {
public:
    UsbDirect();
    ~UsbDirect();

    bool start();   // connects to io-usb; false (logged) when it refuses, and off QNX
    void stop();    // links must be closed first
    // Called (io-usb's thread) after each insertion / removal: wakes the accessory watch.
    static void setChangeHook(void (*fn)());

    // Accessory devices (18d1:2d00-2d05) that io-usb reported at least min_age_s ago and that are still plugged in,
    // as stable keys.
    std::vector<std::string> accessories(double min_age_s = 0);
    // When the accessory now on key appeared (monotonic s), -1 if none: tells a new device on a reused key apart.
    double accessorySeen(const std::string& key);

    // Attaches to accessory `key` and opens its bulk pipes. NULL on failure (logged).
    UsbDirectLink* open(const std::string& key);

    // USB reset of accessory `key`, which must not be open (close its link first). Blocks for the reset. Done, Gone
    // (no longer plugged in / ENODEV: nothing to reset) or Failed (logged). The phone may stay under the same key or
    // come back as a new device: both are normal.
    aoap::ResetResult resetDevice(const std::string& key);

    // True once for an accessory that was already plugged in when start() connected: it went into accessory mode
    // before this daemon ran, so a session of an earlier one may still be running on it.
    bool takePresentAtStart(const std::string& key);

    // Devices other than accessories that have been plugged in for at least min_age_s: asks each one for its AOA
    // protocol (again every second while it does not answer, for up to 2 minutes) and switches the ones that answer to
    // accessory mode with `id`. Blocks for the control transfers (1 s timeout each). Returns how many it switched.
    int switchPhones(const aoap::Identity& id, double min_age_s);

    // Claims the paths medialauncher starts devc-serusb-aoap from and refuses every open of them. true when an open
    // of the path in umass-enum.cfg is now refused (checked, logged). stop() releases it.
    bool claimAoapDriver();
    void releaseAoapDriver();

    // CarPlay: claims the program files the car starts its iPod handlers from (io-fs-media / io-audio -dipod), so
    // they never take a plugged-in iPhone. true when the claim is effective (checked, logged). stop() releases it.
    bool claimIpodHandlers();
    void releaseIpodHandlers();

    // An Apple device (05ac: an iPhone for CarPlay) has been plugged in for at least min_age_s. Never attached here:
    // nbt-carplay (carplay/) takes it.
    bool applePresent(double min_age_s);

    // libusbdi callbacks (no user pointer: one UsbDirect per process).
    void inserted(const void* instance);
    void removed(const void* instance);

private:
    struct Accessory {
        std::string key;
        std::vector<uint8_t> instance;   // usbd_device_instance_t
        double seen_s;                    // monotonic time of the insertion
        UsbDirectLink* link;              // attached, or NULL
        bool present_at_start;            // see takePresentAtStart()
    };
    struct Candidate {                    // a device that may be a phone not yet in accessory mode
        std::string key;
        std::vector<uint8_t> instance;   // usbd_device_instance_t
        double seen_s;
        double next_try_s;
        int last;                         // what the last attempt gave (a SwitchResult), to log changes only
        bool done;                        // switched, or given up
    };
    UsbDirect(const UsbDirect&);
    UsbDirect& operator=(const UsbDirect&);
    friend class UsbDirectLink;
    void released(UsbDirectLink* link);   // link closed: the accessory can be opened again
    Accessory* findAccLocked(const std::string& key);   // mu_ held; NULL when the key is not listed

    pthread_mutex_t mu_;
    mutable pthread_mutex_t claim_mu_;   // guards claim_ and ipod_claim_ (main thread vs watch thread)
    struct usbd_connection* conn_;
    double connected_s_;                 // guarded by mu_: when usbd_connect returned, 0 until then
    std::vector<Accessory> accs_;
    std::vector<Candidate> cands_;
    std::vector<std::pair<std::string, double> > apples_;   // guarded by mu_: Apple devices plugged in (key, seen)
    DriverClaim* claim_;
    DriverClaim* ipod_claim_;            // claimIpodHandlers()
};

class UsbDirectLink {
public:
    bool startRx(UsbRxCallback cb, void* user);
    bool write(const uint8_t* p, size_t n);   // one bulk-out transfer (+ a zero-length one when needed); blocks
    void abort();                             // ends receiving and a write in progress; callbacks stop
    const char* why();                        // why receiving ended
    // After abort(): waits up to 2 s for io-usb to give the transfers back, then detaches and deletes this (true).
    // false: some never came back; they stay io-usb's, so the link is kept (leaked, not deleted) and the accessory
    // stays marked as in use until the phone is unplugged.
    bool close();

private:
    friend class UsbDirect;
    struct RxSlot {              // the one bulk-in read (rxDone's handle)
        UsbDirectLink* link;
        struct usbd_urb* urb;
        uint8_t* buf;
    };
    UsbDirectLink(UsbDirect* owner, const std::string& key, struct usbd_device* dev);
    ~UsbDirectLink();
    bool openPipes(unsigned config, unsigned iface, unsigned alternate);
    bool openFrom(struct usbd_desc_node* ifc, const char* how);   // the bulk in/out pair of one interface
    bool submit();                             // mu_ held: queues the bulk-in read
    void finish(const char* why);              // mu_ held: receiving ended
    void gone();                               // phone unplugged
    static void rxDone(struct usbd_urb* urb, struct usbd_pipe* pipe, void* handle);
    static void txDone(struct usbd_urb* urb, struct usbd_pipe* pipe, void* handle);
    bool transfer(const uint8_t* p, size_t n);

    UsbDirect* owner_;
    std::string key_;
    struct usbd_device* dev_;
    struct usbd_pipe* in_;
    struct usbd_pipe* out_;
    unsigned max_packet_out_;

    pthread_mutex_t mu_;
    pthread_cond_t cv_;
    UsbRxCallback cb_;
    void* user_;
    bool aborting_;
    bool ended_;                 // receiving ended (callback told)
    bool tx_failed_timeout_;     // last transfer() timed out (usbTxTimedOut), not aborted
    char why_[96];
    RxSlot rx_;
    unsigned rx_out_;            // mu_: 1 while the bulk-in read is queued in io-usb
    // Diagnostic for a stall where bulk-in goes silent while bulk-out keeps completing: printed by
    // abort() so the log tells "read queued, nothing came".
    unsigned rx_done_;           // bulk-in completions
    double last_rx_s_;           // monotonic time of the last bulk-in completion, 0 = none

    struct usbd_urb* tx_urb_;
    uint8_t* tx_buf_;
    bool tx_busy_;               // mu_: the bulk-out URB is io-usb's, from usbd_io() until txDone(), even after transfer()
                                 // gave up waiting for it (txDone() hands it back, so close() can free the link)
    bool tx_done_;
    bool tx_ok_;
    bool zlp_ok_;
};

} // namespace nbt

#endif // NBT_USB_DIRECT_HPP
