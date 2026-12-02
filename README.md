# ZMK ESB Split Transport

This is a [ZMK](https://zmk.dev) *Split Transport* module adding support for [Enhanced ShockBurst (ESB)](https://docs.nordicsemi.com/bundle/ncs-latest/page/nrf/protocols/esb/index.html) protocol on Nordic nRF5 Series device.

This work is based on [zmk,wired-split](https://github.com/zmkfirmware/zmk/tree/main/app/src/split/wired), [nRF Connect SDK > ESB Examples](https://docs.nordicsemi.com/bundle/ncs-2.6.4/page/nrf/samples/esb.html) and [ncs-esb-ble-mpsl-demo](https://github.com/too1/ncs-esb-ble-mpsl-demo/).


## What it does

This module uses [nRF Connect SDK (NCS)](https://docs.nordicsemi.com/bundle/ncs-latest/page/nrf/index.html) ESB implementation as communication protocol between ZMK central and peripherals, instead of Zephyr BLE stack. The protocol implementation is supporting two-way data packet communication, packet buffering, packet acknowledgment, and automatic retransmission, etc. All devices could be communicated with predefined semantic address. 

This module also uses [Multi-Protocol Service Layer (MPSL)](https://docs.nordicsemi.com/bundle/ncs-latest/page/nrf/protocols/multiprotocol/index.html) library which provides services for multiprotocol applications that allows the nRF5 radio driver to negotiate for transmission timeslots. 

> [!NOTE]
> Update: BLE + ESB coexistence now works on ZMK 0.4 / Zephyr 4.1 using Nordic's
> SoftDevice Controller (`CONFIG_BT_LL_SOFTDEVICE=y`) with MPSL timeslots. The
> `CONFIG_ZMK_0_4_FIXES` shim (default `y`) adapts the NCS 3.1 SDC HCI driver to
> ZMK's net_buf type convention, and `CONFIG_NRF_SECURITY=y` needs the NCS
> `oberon-psa-crypto` and `mbedtls` modules (see the manifest below). Timeslot
> `Extend failed` / `TS start` churn is normal arbitration with BLE activity.

As result, ZMK central allows to pair BLE host as conventional HID input device (keyboard & mouse) and act as an ESB transceiver simultaneously.

And all ZMK peripherals talk to ZMK central over ESB only with reduced packet overhead.

However, the MCU embedded radio controller in nRF52840 (which i used to develop on) doesn't have enough resource to establish ESB connection and perform BLE advertising & scanning between central and peripheral at the same time.

In short, central doesn't have timeslots to scan peripherals, and peripheral doesn't have timeslots to advertising itself to central. But, central has configed as ESB Primarily Receiver (PRX) and it has free timeslots to advertise itself to HID host.


### TL;DR;
This module has ~~two~~one topologies.
- USB-only Dongle with ONLY ESB is enabling.
   - Dongle connects to HID host via USB.
   - Peripherals connects to Dongle via ESB with same ESB arbitrary address.
   - Min latency is 1ms.
   - Power consumption on TX is a bit less than BLE in long term, it does not keep connected to RX.
   - Sample *zmk-config* for a [Corne 36 keys](https://github.com/foostan/crkbd) with couple [pointabella](https://github.com/badjeff/pointabella) variants and [moudabella](https://github.com/badjeff/moudabella) could be find at [here](https://github.com/badjeff/zmk-config/tree/esb-shield-only/boards/shields/donki36).
- ~~Wireless Split Central or Dongle, with BOTH BLE and ESB is enabling.~~
   - ~~Split Central pairs to HID host via BLE.~~
   - ~~Split Peripherals connects to Split Central via ESB.~~
   - ~~Min latency is 7.5ms + 1ms.~~
   - ~~Power consumption is about 7.5mA @ 4.0v on central, v.s. 0.65mA with only BLE enabling.~~
   - ~~Split Central is limited be pairing to **single** BLE host on nRF52840.
     *(NOTE: There is not enough radio resource to perform BLE advertising once it is connected to a paired host. Not tested on nRF53/54)*~~


## Installation

Include this project on your ZMK's west manifest in `config/west.yml`:
```diff
  [...]
  remotes:
+    - name: badjeff
+      url-base: https://github.com/badjeff
+    - name: nrfconnect
+      url-base: https://github.com/nrfconnect
  projects:
+    - name: zmk-feature-split-esb
+      remote: badjeff
+      revision: main
+    - name: sdk-nrf
+      remote: badjeff
+      revision: v3.1-branch+zmk-fixes
+      path: nrf
+    - name: nrfxlib
+      remote: nrfconnect
+      revision: v3.1-branch
+      repo-path: sdk-nrfxlib
+      path: nrfxlib
+    - name: oberon-psa-crypto
+      remote: nrfconnect
+      revision: ncs-v3.1.1
+      repo-path: sdk-oberon-psa-crypto
+      path: modules/crypto/oberon-psa-crypto
+    # overrides Zephyr's mbedtls project (same path) for NCS nrf_security
+    - name: mbedtls
+      remote: nrfconnect
+      revision: ncs-v3.1.1
+      repo-path: sdk-mbedtls
+      path: modules/crypto/mbedtls
  [...]
```

> [!NOTE]
> Since ZMK 0.4 uses Zephyr 4.1, a patched version of NCS with a couple of default values is needed to pass CMake config validation, plus the `ZMK_0_4_FIXES` compatibility shim (default `y`) for the SDC HCI driver. You can see what was patched in the NCS fork [here](https://github.com/badjeff/sdk-nrf/commits/v3.1-branch%2Bzmk-fixes/). `sdk-oberon-psa-crypto` and `sdk-mbedtls` at `ncs-v3.1.1` are required when `CONFIG_NRF_SECURITY=y` / `CONFIG_MBEDTLS_LIBRARY_NRF_SECURITY=y`.
> Zephyr's own manifest declares `mbedtls` at `modules/crypto/mbedtls`; the top-level manifest entry above overrides it, so `west update mbedtls` fetches the NCS revision instead. A plain `west update` alone is not enough unless this override is present in the manifest used by your CI/GHA build.

Update `{shield}.conf` to enable ESB Split Transport.
```conf
# disable BLE on peripheral
# NOTE: keep default (=y) if pairing a BLE host (HID dongle / wireless split central).
# Set =n for ESB-only peripherals/central.
CONFIG_ZMK_BLE=n

# disable default split transport on central and peripheral
CONFIG_ZMK_SPLIT_BLE=n
CONFIG_ZMK_SPLIT_WIRED=n

# enable split esb transport
CONFIG_ZMK_SPLIT_ESB=y

# assige a source id on peripheral. (no need for central)
# default zero. give an integer (<256) on all peripheral(s)
CONFIG_ZMK_SPLIT_ESB_PERIPHERAL_ID=1

# override ZMK_SPLIT_CENTRAL_PERIPHERAL_COUNT in /app/include/zmk/split/central.h
# (for storing battery state on central)
# NOTE: must >= max(CONFIG_ZMK_SPLIT_ESB_PERIPHERAL_ID)
#       use with CONFIG_ZMK_BATTERY_REPORTING=y
#                CONFIG_ZMK_SPLIT_BLE_CENTRAL_BATTERY_LEVEL_FETCHING=y
CONFIG_ZMK_SPLIT_ESB_PERIPHERAL_COUNT=0

# enable ESB TX radio power +8dB gain (default opt-in)
# NOTE: disable (=n) to search for spots of the weakest signal around you setup
CONFIG_ZMK_SPLIT_ESB_CTLR_TX_PWR_PLUS_8=y

# enable ESB TX send request packet payload with ACK bit
# ESB protocol has built-in retransmit counter (default one), if RX does not response ACK properly.
# disable this iif you are pursuing extreme low latency, not much different in real-life.
CONFIG_ZMK_SPLIT_ESB_PROTO_TX_ACK=y

# enable application level checksum
# default y, disable this if you are pursuing >4k refresh rate
# if enabled, 4-byte-checksum will be sent to catch cross-peripheral radio jam.
CONFIG_ZMK_SPLIT_ESB_MSG_POSTFIX_CRC=y

# The delay between each retransmission of unacknowledged packets
# NOTE: radio will chock if too short
CONFIG_ZMK_SPLIT_ESB_PROTO_TX_RETRANSMIT_DELAY=600

# The number of retransmission attempts before transmission fail
# NOTE: applying less retransmit count on pointer device will lead to lossy but sharper move
CONFIG_ZMK_SPLIT_ESB_PROTO_TX_RETRANSMIT_COUNT=3

# The number of Multi-Protocol Service Layer (MPSL) timeslot sessions
# set 1, if CONFIG_ZMK_BLE is disabled on central or peripherals
# set 2, if CONFIG_ZMK_BLE is enabled on central, which needs BLE and ESB simultaneously
# (** Uncomment below for CONFIG_ZMK_BLE=y **)
# CONFIG_MPSL_TIMESLOT_SESSION_COUNT=2

# BLE + ESB needs Nordic's SoftDevice Controller (Zephyr SW LL cannot share
# the radio with ESB timeslots).
# (** Uncomment below for CONFIG_ZMK_BLE=y **)
# CONFIG_BT_LL_SW_SPLIT=n
# CONFIG_BT_LL_SOFTDEVICE=y
# CONFIG_NRF_SECURITY=y
# CONFIG_MBEDTLS_LIBRARY_NRF_SECURITY=y

# Number of message queue size to buffer ESB payload for TX in between multi-protocol service 
# timeslots (CONFIG_MPSL_TIMESLOT_SESSION_COUNT)
CONFIG_ZMK_SPLIT_ESB_PROTO_MSGQ_ITEMS=64

# qeuue size for both peripheral (EVENT) and central (CMD)
CONFIG_ZMK_SPLIT_ESB_EVENT_BUFFER_ITEMS=64
CONFIG_ZMK_SPLIT_ESB_CMD_BUFFER_ITEMS=16

# Enable RF channel hopping to mitigate interference (default y)
# NOTE: Both TX and RX sides jump to the next pre-computed RF channel
#       after TX attempts failure or corrupted RX data, allowing the
#       link to recover from interference without disconnecting.
CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP=y

# Minimum RF channel offset for 2Mbps ESB (2400 MHz + value)
# NOTE: Sets the lower boundary channel for the ESB frequency hopping pool.
#       When using ESB_BITRATE_2MBPS, the channel range is strictly limited
#       to 2 (2402 MHz) through 80 (2480 MHz) to comply with regulatory
#       bandwidth requirements (FCC/ETSI) and prevent out-of-band emissions.
CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP_CH_MIN=5

# Additional RF channel for each step of hopping (default +18 MHz)
# NOTE: The number of channels the radio skips during each frequency hop.
#       For example, a step of 18 changes the carrier frequency by 18 MHz.
CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP_CH_STEP=18

# Number of channels in hopping sequence (default max 2477 MHz)
# NOTE: The total number of unique frequency hops in the rotation sequence.
#       With a default minimum channel of 5 and a step size of 18, 4 hops
#       will utilize channels 5, 23, 41, 59, and 77 (max frequency 2477 MHz)
#       before wrapping back to the first channel.
CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP_CH_COUNT=4

# Channel hop retry limit for loss-sensitive peripheral events
# Default 6 when RF_CH_HOP is enabled, 0 when disabled
# NOTE: The maximum number of channel hops attempted for loss-sensitive
#       peripheral data (such as keystrokes). If the built-in ESB
#       retransmissions fail on the current frequency, this value
#       defines how many subsequent channel hops the system will
#       execute to try and deliver the packet.
#       Default 2 plus ZMK_SPLIT_ESB_RF_CH_HOP_CH_COUNT for wrapping back
#       after going through full channels.
CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP_EVT_RETRY=6

# Retry counts for event/command types (0 = no retry, default varies)
# NOTE: KEY_POSITION, SENSOR_EVENT, BATTERY_EVENT default to
#       ZMK_SPLIT_ESB_RF_CH_HOP_EVT_RETRY (if > 0) when hopping is enabled
# Input events (key presses): 0 retry - allowing lossful cursor inputs
CONFIG_ZMK_SPLIT_ESB_RETRY_INPUT_EVENT=0
# Key position events: 3 retries (or EVT_RETRY if hopping enabled) - reduce key press loss
CONFIG_ZMK_SPLIT_ESB_RETRY_KEY_POSITION=3
# Sensor events: 2 retries (or EVT_RETRY if hopping enabled)
CONFIG_ZMK_SPLIT_ESB_RETRY_SENSOR_EVENT=2
# Battery events: 1 retry (or EVT_RETRY if hopping enabled)
CONFIG_ZMK_SPLIT_ESB_RETRY_BATTERY_EVENT=1
# Central commands: 1 retry - reduce loss for CPI toggle behavior
CONFIG_ZMK_SPLIT_ESB_RETRY_CMD=1

# Timeout (ms) to clear msgq and retry table when msgq stays full
CONFIG_ZMK_SPLIT_ESB_MSGQ_FULL_TIMEOUT_MS=3000

# Max key position to track and heal lost packet from peripherals
# NOTE: Central shield config, equals to number of keys in keymaps
CONFIG_ZMK_SPLIT_ESB_AUTO_HEAL_KEY_POS_MAX=42

# Use MPSL timeslot to schedule radio
# Default y if BT (auto opt-in whenever Bluetooth is enabled)
# CONFIG_ZMK_SPLIT_ESB_USE_TIMESLOT=n

# another IMPORTANT config for ESB
CONFIG_SYSTEM_WORKQUEUE_STACK_SIZE=4096
CONFIG_ESB_MAX_PAYLOAD_LENGTH=48

# currently, set ESB_TX_FIFO to 1, to workaround ACK issues before NCS 3.1.0 release
# NOTE: should apply to both TX and RX sides
CONFIG_ESB_TX_FIFO_SIZE=1

# Logging!
# CONFIG_ZMK_SPLIT_ESB_LOG_LEVEL_DBG=y

# for Zephyr input subsys
# NOTE: messages needed to be requeued in some input-processors at a very high rate internally,
CONFIG_INPUT_THREAD_STACK_SIZE=4096
CONFIG_INPUT_QUEUE_MAX_MSGS=256

# for battery reporting on RX
# NOTE: CONFIG_ZMK_SPLIT_BLE_CENTRAL_PERIPHERALS is valid for ESB-only, even its look like a BLE-only config.
# NOTE: central will not advertise to any BLE host if ble_profile_count is zero.
#       with simple math:
#       ZMK_BLE_PROFILE_COUNT = (CONFIG_BT_MAX_PAIRED - CONFIG_ZMK_SPLIT_BLE_CENTRAL_PERIPHERALS)
CONFIG_ZMK_BATTERY_REPORTING=y
CONFIG_ZMK_SPLIT_BLE_CENTRAL_BATTERY_LEVEL_FETCHING=y
CONFIG_BT_MAX_PAIRED=2
CONFIG_ZMK_SPLIT_BLE_CENTRAL_PERIPHERALS=2

# for battery reporting on TX
CONFIG_ZMK_BATTERY_REPORTING=y

# for bump up all stack and queue size both central and peripheral
CONFIG_MAIN_STACK_SIZE=4096
CONFIG_IDLE_STACK_SIZE=512
CONFIG_HW_STACK_PROTECTION=y
CONFIG_STACK_SENTINEL=y
CONFIG_LOG_MODE_DEFERRED=y
CONFIG_LOG_BUFFER_SIZE=4096
CONFIG_LOG_MODE_OVERFLOW=y
CONFIG_LOG_PROCESS_THREAD_PRIORITY=10
CONFIG_USB_WORKQUEUE_STACK_SIZE=4096
CONFIG_USB_CDC_ACM_RINGBUF_SIZE=1024
```

And, add ESB arbitrary address to `{shield}.overlay` of your central and peripherals.
```c
/{
    esb_split {
        compatible = "zmk,esb-split";
        // These are arbitrary default addresses. In end user products
        // different addresses should be used for each set of devices.
        base-addr-0 = <0xE7 0xE7 0xE7 0xE7>;
        base-addr-1 = <0xC2 0xC2 0xC2 0xC2>;
        addr-prefix = <0xE7 0xC2 0xC3 0xC4 0xC5 0xC6 0xC7 0xC8>;
    };
};
```

When BLE is enabled as well, select Nordic's SoftDevice Controller for the chosen
`zephyr,bt-hci` node (ESB-only, including MPSL timeslots, does not need this):

```dts
&bt_hci_controller {
	compatible = "nordic,bt-hci-sdc";
	status = "okay";
};
```


## Local Development Setup

Following steps will guide to setup a structure with symbolic linked directories like one below.
This matches the module layout used by ZMK's GitHub Actions build container.
```
+- ${MY_ZMK_DEV_DIR}
   +- zmk
      +- nrf     -> ../zmk-feature-split-esb/nrf
      +- nrfxlib -> ../zmk-feature-split-esb/nrfxlib
      +- modules/crypto
         +- oberon-psa-crypto -> ../../../zmk-feature-split-esb/modules/crypto/oberon-psa-crypto
         +- mbedtls          -> ../../../zmk-feature-split-esb/modules/crypto/mbedtls
   +- zmk-config
   +- zmk-feature-split-esb
      +- nrf
      +- nrfxlib
      +- modules/crypto
         +- oberon-psa-crypto
         +- mbedtls
```

Clone this module repo and pull the NCS repos (including NCS mbedtls and Oberon PSA crypto,
needed by `CONFIG_NRF_SECURITY=y`) via west.
```shell
cd ${MY_ZMK_DEV_DIR}
git clone https://github.com/badjeff/zmk-feature-split-esb.git
cd zmk-feature-split-esb
west init -l config/
west update nrf
west update nrfxlib
west update oberon-psa-crypto
west update mbedtls
```

Clone main ZMK repo and link everything into the paths west would use.
```shell
cd ${MY_ZMK_DEV_DIR}
git clone https://github.com/zmkfirmware/zmk.git
cd zmk
export NRF_MODULE_DIRS="../zmk-feature-split-esb/nrf"
export NRFXLIB_MODULE_DIRS="../zmk-feature-split-esb/nrfxlib"
ln -s "${NRF_MODULE_DIRS}" nrf
ln -s "${NRFXLIB_MODULE_DIRS}" nrfxlib
mkdir -p modules/crypto
ln -s "../../../zmk-feature-split-esb/modules/crypto/oberon-psa-crypto" \
      modules/crypto/oberon-psa-crypto

# `west update` may have put upstream Zephyr mbedtls at modules/crypto/mbedtls.
# Rename that real directory to mbedtls.zephyr.bak before linking the NCS one.
[ -d modules/crypto/mbedtls ] && [ ! -h modules/crypto/mbedtls ] && \
  mv modules/crypto/mbedtls modules/crypto/mbedtls.zephyr.bak
ln -s "../../../zmk-feature-split-esb/modules/crypto/mbedtls" \
      modules/crypto/mbedtls
```

`mbedtls.zephyr.bak` is just the stashed upstream Zephyr mbedtls tree; the build uses the
NCS mbedtls symlinked above. Restore it by renaming it back when you no longer need NCS mbedtls.

Build with *ZMK_EXTRA_MODULES*
```shell
cd ${MY_ZMK_DEV_DIR}/zmk
export NRF_MODULE_DIRS="../zmk-feature-split-esb/nrf"
export NRFXLIB_MODULE_DIRS="../zmk-feature-split-esb/nrfxlib"
export ZMK_ESB_MODULE_DIRS="../zmk-feature-split-esb"
export OBERON_MODULE_DIRS="$(pwd)/modules/crypto/oberon-psa-crypto"
export ZMK_MODULE_DIRS="${ZMK_ESB_MODULE_DIRS};${NRF_MODULE_DIRS};${NRFXLIB_MODULE_DIRS};${OBERON_MODULE_DIRS}"
export SHIELD="corne_left"
export BOARD="nice_nano@2.0.0"
export ZMK_CONFIG_DIR="../zmk-config"
west build -d "build/${SHIELD}" -b "${BOARD}" -S zmk-usb-logging -- \
  -DZMK_EXTRA_MODULES="${ZMK_MODULE_DIRS}" \
  -DSHIELD="${SHIELD}" -DZMK_CONFIG="${ZMK_CONFIG_DIR}"
```

> [!NOTE]
> Do **not** add `modules/crypto/mbedtls` to `ZMK_MODULE_DIRS` / `ZMK_EXTRA_MODULES`.
> Zephyr already discovers it at its standard `modules/crypto/mbedtls` path via the
> symlink above; listing it again registers the module twice.


## License

- See `SPDX-License-Identifier` in each file heading
  * [LicenseRef-Nordic-5-Clause](https://github.com/nrfconnect/sdk-nrf/blob/main/LICENSE) licensed from [nRF Connect SDK](https://docs.nordicsemi.com/bundle/ncs-latest/page/nrf/index.html)
  * [MIT](https://github.com/zmkfirmware/zmk/blob/main/LICENSE) licensed from [ZMK](https://github.com/zmkfirmware/zmk/)
