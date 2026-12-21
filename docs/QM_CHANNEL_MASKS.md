# Quartermaster channel policy discovery

`CHANMASK` lets a host ask which explicit Wi-Fi channel bits this Companion
firmware accepts for a country before constructing a local scanner PLAN.
It reports the existing country table. It does not expand that table or change
the radio configuration.

A host and companion can have different country channel lists even when both
describe the radio as dual-band. For example, this firmware's US profile
accepts 5 GHz bitmap `03fffffe`, ending at channel 165. A host assigning
channels 169, 173 or 177 would receive `PLAN,err,country`. Discovery lets the
host avoid that rejected assignment and give those channels to another
eligible radio, subject to that radio's own country and capability limits.

## Session and command

1. Establish a Quartermaster session with the existing `#HELLO` command and
   verify the identity. Open any underlying transport first in the usual way.
2. Send `#CHANMASK,<CC>` on that same connection, where `<CC>` is exactly one
   supported two-character country code. Codes are case-sensitive. `01` is
   the explicit worldwide profile; unknown codes do not fall back to `01`.
3. Validate the reply checksum, command, status, schema version and echoed
   country. Intersect its masks with the host's permitted channels and the
   user's enabled bands before proposing an assignment.
4. Send PLAN and wait for its own successful acknowledgement before recording
   that assignment as accepted. START, scan completion and link health remain
   separate checks.

The command is newline terminated. It supports the existing optional XOR
checksum after `*`, calculated over the bytes after `#` and before `*`.
The successful result uses the ordinary acknowledgement record:

```text
#CHANMASK,US
@A,<seq>,CHANMASK,ok,1:US:0ffe:03fffffe*<checksum>
```

The detail has four fields separated by colons:

| Field | Meaning |
| --- | --- |
| `1` | Query result schema version, independent of PLAN version |
| `US` | Exact requested country |
| `0ffe` | Four lowercase hexadecimal digits for accepted 2.4 GHz channel bits |
| `03fffffe` | Eight lowercase hexadecimal digits for accepted 5 GHz channel bits |

The ACK command/status fields remain comma-separated. Replies use
the existing `@` record checksum and sequence counter. The result contains no
6 GHz capability, Bluetooth channel allocation, or leaf-node capability.

Bit zero is always clear in the reported masks. In a PLAN, bit zero retains
its existing meaning of disabling a band; zero retains its wildcard meaning.
If the host's intersection for a band is empty, it must use the bit-zero
disable marker rather than the wildcard. The query reports channel bits,
not either PLAN control marker.

For 2.4 GHz, bits 1 through 14 represent channels 1 through 14. For 5 GHz,
bits 1 through 28 represent, in order:

```text
36 40 44 48 52 56 60 64 100 104 108 112 116 120
124 128 132 136 140 144 149 153 157 161 165 169 173 177
```

Existing active/passive restrictions still apply when a PLAN is executed.
The query reports firmware policy, not regulatory certification, successful
SDK initialization, observed RF coverage or a guarantee that a scan completes.
It cannot authorize channels beyond host-side limits.

## Errors and compatibility

| Result | Meaning |
| --- | --- |
| `CHANMASK,err,args` | Missing country, wrong length or extra fields |
| `CHANMASK,err,country` | A two-character code is not in the firmware table |
| `CHANMASK,err,checksum` | The optional command checksum was invalid |
| `CHANMASK,err,unknown` | Older firmware in a Quartermaster session does not implement discovery |

The existing serial line limit still applies. Overlong or non-printable lines
are discarded by the line accumulator without executing a truncated command.
A host must treat a timeout, unknown schema, malformed detail or checksum
failure as an unavailable result, not as permission to scan every channel.
Older firmware can continue to use an independently verified, version-specific
channel contract. A host without such a contract should report that it cannot
confirm the requested assignment.

No new HELLO capability or unsolicited record is emitted, so existing hosts
continue to receive the same identity/capability grammar. The query is optional.
Its reply describes the local Companion radio even while it is in direct-hub
role. It does not describe the attached leaves and must not be substituted for
their own capability/PLAN acceptance checks.

## Ownership and side effects

`CHANMASK` is recognized only in an already active Quartermaster session on
its bound port. Outside that context, USB returns the existing generic unknown
command response and detached UART remains quiet. A query from another port
cannot take over a session. HELLO itself still follows the existing protocol
selection rules; hosts should not probe an unrelated active application by
first sending HELLO.

In a valid session, the query emits an ACK and refreshes the ordinary serial
session keepalive. It does not replace the hub's normal heartbeat commands.
It does not change country, PLAN, scan state, Bluetooth state,
deduplication state, hub storage or radio ownership. It does not invoke the
hub command handler, reset the device, write settings, or change GPIO routing.

Host tests exercise the real command dispatcher on USB and UART, build accepted
PLANs from returned masks for all 45 countries, retain rejection of excluded
bits, and check malformed/checksummed/overlong requests. They also check idle,
running scanner and hub state, other-port queries and competing protocol
ownership. Physical transport and RF acceptance remain separate hardware tests.
