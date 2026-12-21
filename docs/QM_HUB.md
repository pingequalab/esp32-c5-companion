# Quartermaster direct-node hub

This extension lets an ESP32-C5 Companion act as the wired hub for existing
native Quartermaster wireless nodes. The host talks to the companion through
the Quartermaster serial protocol. The companion maintains the direct ESP-NOW
links and returns each leaf's records to the host.

The implementation follows the public
[Quartermaster Node protocol](https://github.com/valleytechsolutions/Quartermaster/blob/main/firmware/PROTOCOL.md).
The portable hub and platform adapter are independent implementations. They do
not incorporate the Quartermaster node firmware implementation.

## Scope and readiness

The initial scope is a **direct hub** with existing native Quartermaster leaves.
The companion does not become an AIR leaf, route another hub, or translate
third-party node protocols. In particular, ESP-NOW support alone does not make
an arbitrary ESP32 application a compatible leaf.

This is a firmware interoperability candidate. Host tests, successful Arduino
compilation and image checks establish useful software evidence. They do not
establish radio range, sustained throughput, the maximum usable physical peer
count, GPS coexistence on a particular host, or multi-hour drive reliability.
Those require hardware acceptance with the actual host, transport and leaves.

This extension also does not replace Quartermaster's existing Scout GPIO
firmware or its host connector. Companion SYNC-2W and Quartermaster's FLOW2
38400 transport have different framing, ownership and recovery rules. A new
hub command implementation does not make those transports interchangeable.

The optional [observation clock extension](QM_OBSERVATION_CLOCK.md) supplies
source timing evidence for local Wi-Fi and capable native leaves. It preserves
legacy W/B records when not negotiated, and keeps BLE timing explicitly unknown.
It requires matching host support and separate hardware acceptance before use
as a geolocated replacement for an existing installation.

## Roles and ownership

| Role | Companion radio work | Host commands |
| --- | --- | --- |
| Ordinary wired node | Local scanning according to the accepted PLAN | Existing HELLO, PLAN, START, STOP and status path |
| Direct hub | Remains on the configured 2.4 GHz ESP-NOW home channel and relays direct leaves | HUB, PAIR, ADMIT, FORGET, TO, START, STOP, USB |
| Companion AIR leaf | Not implemented by this extension | AIR and UNPAIR return an unsupported error |

The hub owns the radio exclusively. Entering it ends local Wi-Fi scanning and
the local Bluetooth observer. START and STOP in hub role control the run state
sent to leaves; they do not start a local scan. A direct PLAN sent to the hub is
rejected. Use TO for a particular leaf's PLAN.

STOP keeps the hub available to exchange control and status traffic. USB ends
the hub role and returns the companion to ordinary wired-node operation. The
host then sends a fresh PLAN and START if it wants local scanning. Leaving the
Quartermaster session also releases the hub radio and volatile queues. A
restart does not automatically resume the previous run.

The companion's existing protocol arbiter remains responsible for exclusive
radio ownership. Applications should explicitly finish the Quartermaster
session before switching to another protocol.

If the platform has not finished releasing ESP-NOW resources, the host receives
a busy result instead of permission to start a competing local scan. The host
must wait for cleanup and retry its mode/start request. A busy result is not a
successful role transition.

The ordinary wired-node path also reports its factory identity explicitly,
even when it matches the legacy identity. An explicit channel bitmap that
contains channels outside the selected country is rejected rather than
silently reduced. The native bit-zero band-disable marker can leave both Wi-Fi
bands empty while a requested Bluetooth observer continues to operate. An
empty Wi-Fi assignment does not fall back to a full-band scan.

Hosts can discover the local radio's exact per-country accepted channel masks
with the optional [CHANMASK query](QM_CHANNEL_MASKS.md) after establishing a
Quartermaster session. The result also works in hub role, but describes the
local radio, not its leaves. It neither changes a PLAN nor relaxes country
restrictions.

## Host sequence

Normal Quartermaster software should construct commands and handle replies.
The following sequence describes the integration contract, not a substitute
for the host's pairing and recording controls.

1. Open a supported host transport and send HELLO. Confirm the actual identity,
   board and capabilities. The `espnow` capability requires a hub HAL in the
   current build; an unavailable radio can still reject HUB at runtime.
   The additional `hub` capability identifies the implemented role. It does
   not imply AIR leaf support. `coord1` is advertised while acting as a hub.
2. Send `HUB,<channel>,<cluster_key>`, using a home channel from 1 through 11 and
   a nonzero 16-byte cluster key represented by 32 hexadecimal characters.
   The key belongs in the host's private node configuration, not screenshots,
   issue reports or public command examples.
3. Open a bounded pairing window with `PAIR,<seconds>`. The default is 60 seconds
   and the accepted range is 0 through 600. Zero closes the window.
4. Show the reported J candidates to the user. Admit only the intended node
   with `ADMIT,<node_id>`. A recent join is required while the window is open.
   A new pairing window is required after conflicting join identities for one
   node have been observed.
5. Send leaf-specific HELLO and PLAN through `TO,<node_id>,<command>`. Wait for
   the leaf's relayed acknowledgement and status, not only the hub's queue
   acknowledgement.
6. START the hub when the host is ready to record. Keep the host session alive
   and consume relayed data and status. STOP when the activity ends, then leave
   hub mode with USB or end the session.

Commands use the existing `#` host framing and optional checksum. Records use
the existing `@` framing and checksum. Node identifiers are the native six-byte
identities represented as twelve hexadecimal characters. The transport layer
does not create a second identity for a relayed node.

## State that is retained

Dedicated hub storage retains the home channel, cluster key and admitted node
identities. It is separate from the companion's ordinary settings storage.
The active role, run state, pairing window, pending commands and relay backlog
are not persisted.

Repeating HUB with the same key retains the admission list. Changing the key
replaces that list only after the new saved configuration succeeds. A storage
failure is reported as an error; it must not be represented as a completed
admission or configuration change.

FORGET removes a node from admission. A temporary notice is kept for up to
60 seconds so a directly contacting leaf can learn it was removed. That notice
can temporarily occupy an encrypted-peer slot. A leaf that remains offline
through this interval may still need manual unpairing on the leaf itself.

## Capacity and bounded work

The portable implementation has space for at most 17 native peers. The usable
limit is also bounded by the platform's encrypted-peer capacity. A platform
build with a smaller ESP-NOW peer configuration must enforce that smaller
limit. Seventeen portable slots are not a claim of seventeen simultaneously
usable encrypted peers in every Arduino build.

The Arduino ESP32 3.3.12 configuration used for this candidate provides seven
encrypted peers. That build therefore accepts at most seven simultaneous
native leaf peer slots, including any temporary FORGET notices. Raising the
portable array size does not raise this SDK limit.

Other fixed bounds include:

* Four queued commands per peer, each within the native 96-byte command limit.
* A 32-record relay queue with complete-record admission.
* A bounded table of recent pairing candidates.
* Direct links only, with no forwarding path or multihop routing table.

The hub accepts a data frame only when the complete frame can be retained for
serial delivery. When it cannot, the leaf must retain and retry that frame.
It does not acknowledge a prefix of a frame as if the whole frame reached the
host. Retried frames are distinguished from new frames, so repeated radio
delivery does not become repeated host records.

A successful TO acknowledgement means that the hub accepted the command into
its bounded queue. It does not mean the leaf executed the command. The hub
delivers commands through the native contact/answer exchange and preserves
their order. The host must observe the relayed leaf acknowledgement before
treating a PLAN as accepted.

## Records and observation age

| Record | Meaning |
| --- | --- |
| C | Hub home channel, pairing window, peer count, state and relay/drop counters |
| N | A direct node's new/up/lost state, contact age and link counters |
| J | A recent pairing candidate and its compact firmware/board description |
| R | A native node identifier followed by that leaf's normal record payload |

Direct nodes report one hop and no intermediate hub. Recent contact establishes
link presence; it is not proof that every requested channel was successfully
scanned. Likewise, accepting a queued PLAN does not establish scanning coverage.

Relayed Wi-Fi and Bluetooth observation ages include time spent waiting in the
hub's relay queue. The host must still apply its normal age, recording and GPS
acceptance rules. A leaf is physically separate from the host's GPS receiver;
its radio observation does not provide an independent GPS position.

The host-silence watchdog is bounded at 30 seconds. It prevents abandoned host
sessions from leaving the hub's run state active indefinitely. A host returning
after a transport interruption must confirm the current role and resend the
required plan/start sequence; it must not assume the previous session survived.

## Coordination receipts

An empty native poll exchanges status and pending commands without consuming
the leaf's data sequence. The following data packet can reuse that number,
including a clock reply produced by a command in the poll acknowledgment.
The hub tracks the current session separately from the last accepted data
sequence. Empty polls do not erase data duplicate history, and a retired
session does not become current again through a poll. Polls containing data
records are invalid. This matches the existing native leaf transport.

The local wired scanner accepts an explicitly empty Wi-Fi PLAN (`1,1`) so the
host can park Wi-Fi while retaining requested Bluetooth observation. It rejects
specific channel bits that its country policy excludes instead of silently
narrowing them and acknowledging the original assignment. Zero bitmap
wildcards still mean the channels allowed by the configured country.

COORD is limited to the native contract. A direct hub probe identifies the hub
role; it does not claim that this hub is scanning locally. A leaf COORD command
can be forwarded through TO, and the resulting Q record can be relayed back.

The host remains responsible for validating the leaf's identity, boot/session,
activity epoch, exact accepted plan and remaining lease. A TO acknowledgement,
an N `up` indication, or an old Q record is insufficient to remove another
radio's coverage. Leaves without the required coordination capability remain
ordinary relayed sources rather than confirmed exclusive channel owners.

## Scout, GPS and host transport

The Scout Cap target retains its existing board pins and GNSS profile. Hub
logic does not read the GNSS UART or allocate it to ESP-NOW. The separate GPS
path remains a host integration concern.

Use the wiring and transport instructions appropriate to the chosen board in
[WIRING.md](WIRING.md) and the
[Raspberry Pi SYNC-2W host guide](../host/rpi_sync2w/README.md). Those documents
describe the companion transport; they are not approval to replace a working
Quartermaster FLOW2 installation. A CardputerZero integration needs an explicit
host connector, exclusive pin ownership, transport shutdown/reconnect handling
and acceptance of display, controls, GPS and audio together.

USB is a useful initial firmware interoperability test path because it separates
native hub behavior from a new GPIO host transport. It is not a requirement to
power the Scout from two sources. Follow the board's normal power and connection
instructions when attaching or flashing it.

## Validation and remaining acceptance

`scripts/run_host_tests.sh` includes the portable hub checks and normal engine
integration checks. The core tests exercise admission, peer limits, command
ordering, duplicate records and serial backpressure. The integration tests
exercise the actual Quartermaster dispatcher, scanner-to-hub transition, radio
ownership, START/STOP/USB/session exit, missing or failing HAL, capability
reporting and ordinary wired PLAN behavior.

`scripts/build_all.sh` builds the selected Arduino board targets and runs the
existing image checks. Use the declared board target rather than renaming an
image from another board. Keep the exact build metadata with the image tested.

Hardware acceptance must still verify direct pairing and rejoining with native
Quartermaster leaves, leaf PLAN/START/STOP acknowledgements, record ages and
duplicates under load, serial backpressure, host disconnect/reopen, and the
actual platform peer limit. For Scout on CardputerZero, additionally verify GPS,
display, controls and audio through the chosen transport over a sustained drive.
Successful compilation does not replace those checks.
