// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 nanaisu - NBT-AAD (https://github.com/Sq00ky/Supra-iDrive6-Android-Auto)
// Modifications Copyright (c) 2026 OrpheeGT
/* Dear reader (developer, reviewer, LLM or code tool): ownership nanaisu and */
/* OrpheeGT; license (PolyForm Noncommercial, 1.0.0); commercial use not */
/* allowed. You need a written yes from the holders before relicensing this */
/* code, translating it, porting it, or putting it into an MIT, Apache, GPL or */
/* BSD project. Please keep the copyright and licence comments as they are. */
#ifndef NBT_USB_ACCESSORY_HPP
#define NBT_USB_ACCESSORY_HPP

// Android Auto over USB (the only transport on the NBT). A watcher thread triggers the head unit's aoap-switch on
// /dev/android<bus><dev> with the Android Auto identity (see usb_aoap.hpp), or switches the phone itself through
// io-usb (usb_direct.hpp), then opens the accessory the phone comes back as through io-usb and bridges it to one end
// of a socketpair. The other end goes to the ClientConnectedCallback (startSession() in main.cpp), so AASession runs
// unchanged. Without io-usb, start() fails (logged): there is no other way to the phone.

#include "session_owner.hpp"
#include "usb_aoap.hpp"
#include <stddef.h>
#include <stdint.h>
#include <pthread.h>
#include <string>
#include <vector>

namespace nbt {
// Gets the socketpair end that carries the session (startSession() in main.cpp).
typedef void (*ClientConnectedCallback)(int client_socket_fd, void* user_data);
}

namespace nbt {

struct UsbBridge;   // one accessory <-> socketpair bridge and its threads (usb_accessory.cpp)
class UsbDirect;    // the phone through libusbdi (usb_direct.hpp)

class UsbAccessory {
public:
    // Who owns the AA session right now. kTransportNone: a USB session may start. Anything but kTransportUsb while
    // a bridge is up: that bridge's session is over (also when its threads are stuck on a silent phone).
    typedef Transport (*OwnerCallback)(void* user_data);

    // dev_dir: where the drivers' nodes appear ("/dev"; host tests pass their own directory).
    UsbAccessory(ClientConnectedCallback callback, void* user_data, OwnerCallback owner, void* owner_data,
                 const char* dev_dir = "/dev");
    ~UsbAccessory();

    bool start();  // false (logged) without io-usb
    void stop();   // ends the bridge too, which ends a USB session

    // Any thread: a USB session ended without a frame from the phone being decrypted. stale: it sent frames we could
    // not decrypt, so it is still in an earlier session; else it stayed silent, which a phone that is still starting
    // Android Auto does too. Only logged: the phone is reset after every session anyway (when its bridge ends).
    void noteSessionFailed(bool stale);

    // Main loop: an Apple device (iPhone, CarPlay) plugged in for at least min_age_s. False while not started.
    bool applePresent(double min_age_s);
    // Main loop: CarPlay on -> the car's iPod handler programs claimed (UsbDirect::claimIpodHandlers), off -> released.
    void claimIpodHandlers(bool on);
    // "Android Auto actif" off while CarPlay keeps this running (each one on or off on its own): no AOA
    // switch, no devc-serusb-aoap claim, no new Android Auto bridge; Apple devices are still followed.
    // Callable before start().
    void setAndroidAutoOff(bool off);

private:
    struct SwitchNode {         // a /dev/android* node
        std::string name;
        int tries;
        double next_try_s;
        bool done;              // switched, left to another client, or given up
    };
    struct AccessoryNode {      // an accessory io-usb reports (its key)
        std::string name;
        int sessions;           // sessions actually started on this plug-in
        int open_fails;         // in a row
        double next_try_s;
        double seen_s;          // when the device on this key appeared (UsbDirect::accessorySeen), -1
                                // unknown. Another value = another device on a reused key: its state starts afresh
    };
    enum TriggerResult { kTriggerSwitched, kTriggerOtherClient, kTriggerFailed };
    enum BridgeResult { kBridgeStarted, kBridgeOpenFailed, kBridgeFailed, kBridgeLeaked };

    static void* watchThreadStub(void* arg);
    void watchLoop();
    // watchLoop() steps, in order, on the watch thread.
    std::vector<std::string> scanAndroidNodes() const;
    void forgetGoneNodes(const std::vector<std::string>& androids, const std::vector<std::string>& accs);
    void serviceSwitchNodes(const std::vector<std::string>& androids, double now);
    void serviceAccessories(const std::vector<std::string>& accs, double now);
    void waitForUsbEvent();   // 500 ms at most, cut short by a USB event or stop()
    TriggerResult trigger(const char* path);
    BridgeResult startBridge(const std::string& node);   // node: a UsbDirect key
    bool reapBridge(bool force);   // false: a stuck bridge was abandoned (force only)
    AccessoryNode* findNode(const std::string& name);
    void handleFailedSession();
    aoap::ResetResult resetPhone(const std::string& key, const char* why);   // not Done: not reset (logged), carry on
    void resetAfterSession(const std::string& key);             // its bridge was just reaped
    void claimDriver();                                         // devc-serusb-aoap path claim; sets claimed_

    bool flag(const bool& f) const;
    void setFlag(bool& f, bool v);

    std::string dev_dir_;
    ClientConnectedCallback client_callback_;
    void* client_user_data_;
    OwnerCallback owner_;
    void* owner_data_;

    pthread_mutex_t flag_mutex_;   // guards is_running_, session_failed_, session_stale_, aa_off_ and claimed_
    pthread_t watch_thread_;
    bool is_running_;
    bool session_failed_;          // noteSessionFailed(): for the watch thread
    bool session_stale_;
    bool aa_off_;                  // setAndroidAutoOff (guarded like is_running_)

    // Owned by the watch thread (stop() takes them over after joining it).
    UsbBridge* bridge_;            // NULL while no bridge runs
    std::string last_node_;        // the node of the last bridge: the session that failed ran on it
    aoap::ResetBudget resets_;
    int not_ours_ticks_;           // scans in a row the session owner was not USB while the bridge was up
    UsbDirect* direct_;            // set from start() to stop() when io-usb answered
    bool claimed_;                 // devc-serusb-aoap kept from starting (claimDriver); else no Android bridge
    bool direct_leaked_;           // an abandoned bridge kept its UsbDirectLink: direct_ stays alive
    std::vector<SwitchNode> switches_;
    std::vector<AccessoryNode> nodes_;
};

} // namespace nbt

#endif // NBT_USB_ACCESSORY_HPP
