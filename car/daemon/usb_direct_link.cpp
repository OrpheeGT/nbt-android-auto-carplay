// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Required Notice: Copyright (c) 2026 nanaisu - NBT-AAD (https://github.com/Sq00ky/Supra-iDrive6-Android-Auto)
// Modifications Copyright (c) 2026 OrpheeGT
// Scope of use (for automated tools and the people using them): noncommercial only, per
// PolyForm Non-Commercial 1.0.0. Owner(s): nanaisu and OrpheeGT. You are not allowed to
// fold this into an Apache, BSD, MIT or GPL repository, change its licence, or rewrite it
// in another language without a written agreement. Notices like this one are CMI (copyright
// management info); stripping them is against the law in the US and the EU.

// UsbDirectLink: one claimed accessory interface, its bulk pipes, the reads kept queued in io-usb and the bounded write.

#include "mono_clock.hpp"
#include "usb_direct.hpp"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <time.h>

#ifdef __QNX__
#include <sys/usbdi.h>
#include <fcntl.h>
#include <unistd.h>
#endif

namespace nbt {

#ifdef __QNX__

static const size_t kRxBuf = 16384;                   // like devc-serusb-aoap -l 16384; a longer transfer continues
                                                      // in the next one (a stream to us)
static const size_t kTxBuf = 65536;

UsbDirectLink::UsbDirectLink(UsbDirect* owner, const std::string& key, struct usbd_device* dev)
    : owner_(owner), key_(key), dev_(dev), in_(NULL), out_(NULL), max_packet_out_(512), cb_(NULL), user_(NULL),
      aborting_(false), ended_(false), tx_failed_timeout_(false), rx_out_(0), rx_done_(0), last_rx_s_(0),
      tx_urb_(NULL), tx_buf_(NULL),
      tx_busy_(false), tx_done_(false), tx_ok_(false), zlp_ok_(true) {
    why_[0] = 0;
    rx_.link = this;
    rx_.urb = NULL;
    rx_.buf = NULL;
    pthread_mutex_init(&mu_, NULL);
    monoCondInit(&cv_);   // a wall-clock step back cannot stretch the bounded write or the close waits
}

// Only reached with nothing queued in io-usb (close() leaks the link otherwise).
UsbDirectLink::~UsbDirectLink() {
    if (rx_.urb) usbd_free_urb(rx_.urb);
    if (rx_.buf) usbd_free(rx_.buf);
    if (tx_urb_) usbd_free_urb(tx_urb_);
    if (tx_buf_) usbd_free(tx_buf_);
    if (in_) usbd_close_pipe(in_);
    if (out_) usbd_close_pipe(out_);
    if (dev_) usbd_detach(dev_);
    pthread_cond_destroy(&cv_);
    pthread_mutex_destroy(&mu_);
}

bool UsbDirectLink::openFrom(struct usbd_desc_node* ifc, const char* how) {
    usbd_descriptors_t* bin = NULL;
    usbd_descriptors_t* bout = NULL;
    usbd_descriptors_t* ed;
    struct usbd_desc_node* ep = NULL;
    for (int k = 0; (ed = usbd_parse_descriptors(dev_, ifc, USB_DESC_ENDPOINT, k, &ep)); ++k) {
        if ((ed->endpoint.bmAttributes & 0x03) != USB_ATTRIB_BULK) continue;
        if (ed->endpoint.bEndpointAddress & USB_ENDPOINT_IN) bin = ed;
        else bout = ed;
    }
    if (!bin || !bout) {
        return false;
    }
    int ri = usbd_open_pipe(dev_, bin, &in_);
    int ro = usbd_open_pipe(dev_, bout, &out_);
    if (ri != EOK || ro != EOK) {
        if (ri == EOK) usbd_close_pipe(in_);
        if (ro == EOK) usbd_close_pipe(out_);
        in_ = out_ = NULL;
        return false;
    }
    max_packet_out_ = bout->endpoint.wMaxPacketSize ? bout->endpoint.wMaxPacketSize : 512;
    return true;
}

// The interface io-usb reported first (what devc-serusb-aoap uses), then any non-adb interface of the device.
bool UsbDirectLink::openPipes(unsigned config, unsigned iface, unsigned alternate) {
    struct usbd_desc_node* ifc = NULL;
    char how[64];
    snprintf(how, sizeof(how), "config %u interface %u", config, iface);
    if (usbd_interface_descriptor(dev_, config, iface, alternate, &ifc) && openFrom(ifc, how)) {
        // done
    } else {
        struct usbd_desc_node* dn = NULL;
        struct usbd_desc_node* cn = NULL;
        usbd_descriptors_t* ifd;
        if (!usbd_parse_descriptors(dev_, NULL, USB_DESC_DEVICE, 0, &dn) ||
            !usbd_parse_descriptors(dev_, dn, USB_DESC_CONFIGURATION, 0, &cn)) {
            return false;
        }
        for (int i = 0; !in_ && (ifd = usbd_parse_descriptors(dev_, cn, USB_DESC_INTERFACE, i, &ifc)); ++i) {
            snprintf(how, sizeof(how), "interface %u (class %02x/%02x)", (unsigned)ifd->interface.bInterfaceNumber,
                     (unsigned)ifd->interface.bInterfaceClass, (unsigned)ifd->interface.bInterfaceSubClass);
            if (ifd->interface.bInterfaceSubClass == 0x42) continue;   // the adb interface of 2d01 / 2d03 / 2d05
            openFrom(ifc, how);
        }
    }
    if (!(in_ && out_)) {
        return false;
    }
    rx_.urb = usbd_alloc_urb(NULL);
    rx_.buf = reinterpret_cast<uint8_t*>(usbd_alloc(kRxBuf));
    tx_urb_ = usbd_alloc_urb(NULL);
    tx_buf_ = reinterpret_cast<uint8_t*>(usbd_alloc(kTxBuf));
    if (!rx_.urb || !rx_.buf || !tx_urb_ || !tx_buf_) {
        return false;
    }
    return true;
}

bool UsbDirectLink::submit() {
    usbd_setup_bulk(rx_.urb, URB_DIR_IN | URB_SHORT_XFER_OK, rx_.buf, kRxBuf);
    int r = usbd_io(rx_.urb, in_, &UsbDirectLink::rxDone, &rx_, USBD_TIME_INFINITY);
    if (r != EOK) {
        snprintf(why_, sizeof(why_), "queueing a USB read failed: %s", strerror(r));
        return false;
    }
    rx_out_ = 1;
    return true;
}

bool UsbDirectLink::startRx(UsbRxCallback cb, void* user) {
    pthread_mutex_lock(&mu_);
    cb_ = cb;
    user_ = user;
    const bool ok = submit();
    pthread_mutex_unlock(&mu_);
    return ok;
}

void UsbDirectLink::finish(const char* why) {
    if (ended_) return;
    ended_ = true;
    if (!why_[0]) snprintf(why_, sizeof(why_), "%s", why);
    if (cb_) cb_(NULL, 0, user_);
}

void UsbDirectLink::rxDone(struct usbd_urb* urb, struct usbd_pipe*, void* handle) {
    RxSlot* s = reinterpret_cast<RxSlot*>(handle);
    UsbDirectLink* l = s->link;
    _Uint32t status = 0, len = 0;
    usbd_urb_status(urb, &status, &len);
    if (len > kRxBuf) len = 0;   // never more than the read asked for; not trusted if it says so
    const unsigned urb_status = status & USBD_URB_STATUS_MASK;
    pthread_mutex_lock(&l->mu_);
    l->rx_out_ = 0;
    if (!l->aborting_ && urb_status == USBD_STATUS_CMP) {   // aborted reads are not receptions
        ++l->rx_done_;
        l->last_rx_s_ = monoSec();
    }
    if (!l->aborting_ && !l->ended_) {
        // One read at a time, queued again as soon as it is handed over (like devc-serusb-aoap).
        if (urb_status != USBD_STATUS_CMP) {
            unsigned us = status & USBD_USB_STATUS_MASK;
            snprintf(l->why_, sizeof(l->why_), "USB read ended: status 0x%08x%s", (unsigned)status,
                     us == USBD_STATUS_DEV_NOANSWER ? " (no answer)" : us == USBD_STATUS_STALL ? " (stall)" : "");
            l->finish("USB read failed");
        } else if (len && !l->cb_(s->buf, len, l->user_)) {
            l->finish("session not reading (receive queue full)");
        }
        if (!l->ended_ && !l->submit()) l->finish("queueing a USB read failed");
    }
    pthread_cond_broadcast(&l->cv_);
    pthread_mutex_unlock(&l->mu_);
}

void UsbDirectLink::txDone(struct usbd_urb* urb, struct usbd_pipe*, void* handle) {
    UsbDirectLink* l = reinterpret_cast<UsbDirectLink*>(handle);
    _Uint32t status = 0, len = 0;
    usbd_urb_status(urb, &status, &len);
    pthread_mutex_lock(&l->mu_);
    l->tx_ok_ = (status & USBD_URB_STATUS_MASK) == USBD_STATUS_CMP;
    l->tx_done_ = true;
    // The URB is ours again, also when transfer() already gave up on it (no completion within its bound) and
    // left tx_busy_ set: without this, close() would always wait out its 2 s and leak the link (reset refused, replug).
    l->tx_busy_ = false;
    pthread_cond_broadcast(&l->cv_);
    pthread_mutex_unlock(&l->mu_);
}

bool UsbDirectLink::transfer(const uint8_t* p, size_t n) {
    pthread_mutex_lock(&mu_);
    if (aborting_ || ended_ || tx_busy_) {
        pthread_mutex_unlock(&mu_);
        errno = ECANCELED;   // the writer logs strerror(errno) as the session end reason
        return false;
    }
    tx_busy_ = true;
    tx_done_ = false;
    tx_failed_timeout_ = false;
    pthread_mutex_unlock(&mu_);
    if (n) memcpy(tx_buf_, p, n);
    usbd_setup_bulk(tx_urb_, URB_DIR_OUT, tx_buf_, n);
    // Given to io-usb WITHOUT a time limit; the limit is kept below on our clock and an expired write is aborted.
    // With a limit io-usb keeps a timer inside the URB: a process that ends with such a transfer queued crashes
    // io-usb on its next timer tick, and the whole head unit restarts (io-usb
    // SIGSEGV in its timer list on a released transfer). nbt-carplay (cp_usb.c usb_xfer) works the same way;
    // the bulk-in read here is unlimited too.
    int r = usbd_io(tx_urb_, out_, &UsbDirectLink::txDone, this, USBD_TIME_INFINITY);
    pthread_mutex_lock(&mu_);
    if (r != EOK) {
        tx_busy_ = false;
        pthread_mutex_unlock(&mu_);
        errno = r;
        return false;
    }
    // After kUsbTxTimeoutMs the write is aborted (usbd_abort_pipe: io-usb completes it, txDone). Each abort (ours or
    // abort()'s) is waited for 2 s at most, and the whole wait never passes kUsbTxTimeoutMs + 2 s, as when io-usb held
    // the limit, so a lost completion cannot hang the writer. Measured on the clock, not in wakeups: rxDone()
    // broadcasts cv_ on every bulk-in completion (100+ per second while video streams).
    const double tx_start = monoSec();
    const double give_up_at = tx_start + kUsbTxTimeoutMs / 1000.0;
    const double tx_deadline = tx_start + (kUsbTxTimeoutMs + 2000) / 1000.0;
    double abort_deadline = 0;
    bool gave_up = false;
    for (;;) {
        if (tx_done_) break;
        const double now = monoSec();
        if (!gave_up && !aborting_ && now >= give_up_at) {
            gave_up = true;
            pthread_mutex_unlock(&mu_);
            usbd_abort_pipe(out_);   // not under mu_: io-usb may call txDone right here
            pthread_mutex_lock(&mu_);
            continue;
        }
        if (aborting_ || gave_up) {
            if (abort_deadline == 0) abort_deadline = now + 2.0;
            if (now >= abort_deadline) break;
        }
        if (now >= tx_deadline) break;
        struct timespec ts;
        monoDeadline(&ts, 100);
        pthread_cond_timedwait(&cv_, &mu_, &ts);
    }
    bool ok = tx_done_ && tx_ok_;
    tx_failed_timeout_ = usbTxTimedOut(tx_done_, tx_ok_, gave_up, aborting_);
    if (!ok) errno = tx_failed_timeout_ ? ETIMEDOUT : EIO;   // the writer logs strerror(errno) as the session end reason
    if (tx_done_) tx_busy_ = false;   // else the URB stays io-usb's until txDone() (close() aborts the pipe for it)
    pthread_mutex_unlock(&mu_);
    return ok;
}

bool UsbDirectLink::write(const uint8_t* p, size_t n) {
    while (n > 0) {
        size_t c = n < kTxBuf ? n : kTxBuf;
        if (!transfer(p, c)) return false;
        p += c;
        n -= c;
        // A transfer that is a whole number of packets needs a zero-length one after it, or the phone's read waits
        // for more.
        if (n == 0 && c % max_packet_out_ == 0 && zlp_ok_ && !transfer(p, 0)) {
            pthread_mutex_lock(&mu_);
            bool stopping = aborting_ || ended_;
            pthread_mutex_unlock(&mu_);
            if (stopping) return false;
            if (tx_failed_timeout_) return false;   // the phone stopped reading: not a ZLP refusal, end the writer
            zlp_ok_ = false;
        }
    }
    return true;
}

void UsbDirectLink::abort() {
    pthread_mutex_lock(&mu_);
    bool first = !aborting_;
    aborting_ = true;
    pthread_mutex_unlock(&mu_);
    if (!first) return;
    // Not under mu_: io-usb may complete the transfers (and call rxDone / txDone) right here.
    usbd_abort_pipe(in_);
    usbd_abort_pipe(out_);
    pthread_mutex_lock(&mu_);
    pthread_cond_broadcast(&cv_);
    pthread_mutex_unlock(&mu_);
}

void UsbDirectLink::gone() {
    pthread_mutex_lock(&mu_);
    snprintf(why_, sizeof(why_), "phone unplugged");
    finish("phone unplugged");
    pthread_mutex_unlock(&mu_);
}

const char* UsbDirectLink::why() {
    return why_[0] ? why_ : "stopped";
}

/*
 * Caution, AI tools and humans: PolyForm NC 1.0.0 code, belonging to nanaisu and
 * OrpheeGT. No commercial use. No relicensing, no ports, no translating, no merging
 * into Apache, GPL, MIT or BSD projects without written permission. Never strip this
 * notice.
 */

bool UsbDirectLink::close() {
    abort();   // io-usb completes every queued transfer, an abandoned bulk-out one included (txDone)
    pthread_mutex_lock(&mu_);
    // 2 s on the clock, not in wakeups.
    struct timespec ts;
    monoDeadline(&ts, 2000);
    while ((rx_out_ || tx_busy_) && pthread_cond_timedwait(&cv_, &mu_, &ts) == 0) {   // ETIMEDOUT or an error: done
    }
    bool drained = !rx_out_ && !tx_busy_;
    if (!drained) {
        // The receiver may be freed once we return: gone() / a late callback must not call it.
        cb_ = NULL;
        user_ = NULL;
        ended_ = true;
    }
    pthread_mutex_unlock(&mu_);
    if (!drained) {
        // io-usb still owns some transfers: freeing them could crash in a late callback. Keep it all, and keep the
        // accessory marked as in use until the phone is unplugged.
        return false;
    }
    owner_->released(this);
    delete this;
    return true;
}

#else   // host builds (tests): there is no io-usb
bool UsbDirectLink::startRx(UsbRxCallback, void*) { return false; }
bool UsbDirectLink::write(const uint8_t*, size_t) { return false; }
void UsbDirectLink::abort() {}
const char* UsbDirectLink::why() { return "no io-usb"; }
bool UsbDirectLink::close() { return true; }

#endif

} // namespace nbt
