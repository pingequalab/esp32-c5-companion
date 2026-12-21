# Quartermaster observation clock extension, version 1

This optional extension supplies source-clock evidence for locating Wi-Fi observations against historical host GPS. It is independent of channel ownership, pairing and link protection. It does not change scan channels, dwell durations, GPS wiring, or any other protocol.

The capability is `obsclock1`. A host that does not negotiate it continues to receive ordinary W/B records. HELLO gains the capability name; the existing W/B field grammar and checksums are unchanged. BLE remains an ordinary B record because its controller-to-RF timing uncertainty is unknown.

## Wire contract

Commands use the existing optional command checksum. Responses use the existing XOR of the bytes after `@` and before `*`, followed by two checksum hex digits and LF. Every complete response remains at most 240 bytes.

```text
#CLOCK,<session16>,<token16>
@T,1,<session16>,<token16>,<boot8>,<uptime8>*HH
@O,1,<session16>,<boot8>,<earliest8>,<latest8>,W,<unchanged W fields>*HH
@R,<source-id12>,@T,1,<session16>,<token16>,<boot8>,<uptime8>*HH
@R,<source-id12>,@O,1,<session16>,<boot8>,<earliest8>,<latest8>,W,<unchanged W fields>*HH
```

- `session16` and `token16` are exactly 16 lowercase hexadecimal digits and must not be all zero. A host chooses a fresh session for each recording/link generation and a distinct token for each outstanding probe. They are correlation identifiers, not credentials.
- `boot8` is a nonzero eight-digit lowercase hexadecimal incarnation of this source's millisecond clock. It remains stable for the lifetime of the protocol instance and changes when a new firmware instance starts. A host must validate it with fresh correlated replies; it must not rely on the identifier alone as evidence of freshness.
- `uptime8`, `earliest8`, and `latest8` are eight-digit lowercase hexadecimal unsigned 32-bit millisecond values, modulo 2^32, in that source's clock. Zero is a valid clock value.
- O contains the complete unchanged W body, including its sequence, age, MAC, signal, channel, security fields and SSID. There is no inner W `@` or inner checksum. The single outer checksum covers the complete envelope.
- R retains the existing relay grammar: the inner O/T does start with `@`, but still has no inner checksum. The source ID is the established immediate native leaf. A hub does not substitute its own clock or identity for that source.
- A valid CLOCK yields T only, not an additional successful A acknowledgment. Invalid arguments yield the ordinary `A,...,CLOCK,err,args`. Failure to establish a nonzero clock incarnation yields `err,clock`. Failed transport admission does not enable a new session.

The firmware samples uptime while processing the fresh CLOCK request, before queuing T. A delayed queued reply retains this frozen value. The host must retain its send and complete-receipt times for the matching token. Neither periodic S status nor a SYNC-2W empty frame replaces this exchange.

## Session and source rules

The first successfully admitted T enables the requested session. Repeating CLOCK with the same session refreshes the host's clock evidence without changing source eligibility or restarting a scan. Changing the session invalidates the previous timing session before attempting the reply.

START, STOP, an accepted PLAN, accepted role changes, protocol reset and port/session exit invalidate local timing. Negotiate CLOCK after START or a replacement PLAN. A rejected PLAN leaves the current timing session unchanged. An ongoing scan is not interrupted by CLOCK; a scan whose conservative lower bound predates the new session remains ordinary W. An older observation never acquires a new session merely because it was emitted later.

For local Wi-Fi, RadioCore retains the actual scan-phase start and the completion/collection time with the corresponding AP update. The interval includes one additional millisecond at each edge for quantization. Results from distinct phases retain their own intervals. AP-slot reuse, direct updates without a phase bound and table clears invalidate the old interval. An out-of-phase HAL timestamp, ambiguous half-range span or invalid age stays ordinary W.

A timed record is constructed and admitted as one complete line. Failure does not credit the Wi-Fi dedup report or emit a detachable sidecar. A later successful observation carries its own interval. The transport can fragment a complete line into SYNC-2W frames without altering that identity.

## Native leaf relay

A capable host can use the existing `#TO,<source-id12>,CLOCK,<session16>,<token16>` route. The native leaf must independently implement and advertise this extension; the hub cannot manufacture timing evidence for an older leaf.

The hub preserves O/T bytes exactly through packet admission, bounded relay queuing and retransmission suppression. Legacy W/B keep the existing age adjustment. O's source interval and T's source sample are never adjusted by the hub clock. Independent leaf and hub clock offsets therefore remain explicit.

Already queued O/T records may survive a hub STOP/START, but keep their original source session, incarnation and event/sample times. The host must reject old sessions, old tokens, expired mappings and records outside the current recording. Starting again cannot turn queued data into a current observation. There is no new unbounded queue: the existing whole-packet admission and 32-record relay bound remain in place.

## Host interpretation

The host must require a current session, verified source identity, matching incarnation and fresh token-correlated sample before locating O. A direct link and each relayed leaf require separate clock maps. There is no raw subtraction between a leaf clock and the hub or Pi clock.

Map both source interval endpoints conservatively into host monotonic time using the complete request/response bracket, timestamp quantization and an explicit clock-rate error allowance. Modulo differences at or above half the 32-bit clock range are ambiguous. Reject reset, inconsistent progression, excessive delay, stale mapping or implausibly future evidence.

Quartermaster's current policy uses an explicitly assumed 10,000 ppm rate bound, a clock roundtrip no greater than 500 ms, an anchor no older than five seconds, and an observation age no greater than 15 seconds. Probes are bounded to four per second per physical connection, shared by that connection and its leaves, with one outstanding request per connection and approximately one probe per source every two seconds. Clock drift over the complete mapping interval is included in the uncertainty budget. This is a conservative configured assumption, not a measured oscillator certification. Its GPS placement policy also limits the complete uncertainty interval to 1,000 ms and requires historical GPS coverage. A longer scan interval can correctly remain unplaced.

The legacy W age field remains useful for display and legacy clients, but must not replace O's source interval. Unknown BLE and legacy W records must not borrow the arrival position. Missing timing evidence is an unplaced sighting, not a zero-age sighting.

## Size fixtures and resources

Worst-case W field widths, including a 32-byte SSID, produce a 191-byte complete O line and a 207-byte complete R/O line. The same O fits the native leaf's 210-byte limit. Companion's 240-byte line limit, native command bound and relay queue sizes are unchanged.

RadioCore adds a fixed eight-byte interval per AP slot, 2,048 bytes for 256 slots. The 64-byte ApRecord limit and shared 32 KiB session scratch pool are unchanged.

This known clock reply is a checksum fixture; the final `\\n` below denotes one LF byte:

```text
@T,1,0123456789abcdef,1111111111111111,55aa1234,000003e8*15\n
```

The conservative maximum-width fixture below is a parser/resource test, not a valid channel or event interval. Its complete direct wire length is 191 bytes including LF:

```text
@O,1,ffffffffffffffff,ffffffff,ffffffff,ffffffff,W,4294967295,4294967295,FF:FF:FF:FF:FF:FF,-128,255,65535,255,255,255,ffff,ffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffff*19\n
```

Its relayed equivalent is 207 bytes including LF:

```text
@R,020304050607,@O,1,ffffffffffffffff,ffffffff,ffffffff,ffffffff,W,4294967295,4294967295,FF:FF:FF:FF:FF:FF,-128,255,65535,255,255,255,ffff,ffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffff*0A\n
```

## Validation scope

Host tests cover unchanged legacy W bytes, correlated frozen samples, source intervals and wrap, unknown BLE, session changes during an in-flight scan, START/STOP fencing, atomic backpressure, relay delay and duplicate packets, and the size limits above. Hardware acceptance remains separate: delayed USB/GPIO reads, independent native leaves, GPS history, repeated stop/reopen and multi-hour operation must be checked before describing this as a replacement for an already validated installation.

