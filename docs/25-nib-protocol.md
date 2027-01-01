<!--
SPDX-License-Identifier: CC-BY-4.0
Copyright 2026 Lucas S. Hindman
-->

# The NIB protocol: spikes in and out of a network, on any board — design

**Status: 2026-12-24. Steps P1 and P2 of §9 are built (the tile's side, §7.1, and the board's library,
§8); the rest is design.** What exists is the live world of `docs/24-sensors-and-actuators.md` with this
note's events in both directions, the host standing in for the board over USB (`tools/nib/fake.py`), and
`nib/nib_core.c` talking to the controller's code in the simulator. No board has been on a wire yet: on the
tile the controller's messages still go nowhere. This note replaces that note's §4 (protocol) and §6.2 (outputs), and widens its scope: one
protocol for the tile and for a large host, on more than one kind of microcontroller.

The decisions it rests on (2026-12-23):

1. **A standard, not one board's firmware.** A Neuromorphic Interface Board (NIB) is any board that
   speaks this protocol. The first two are the RP2350 and the ESP32 (§8).
2. **Outputs carry the neuron, as inputs do.** Both directions are (channel, neuron) events. The
   counts of `NIB_ACT` go.
3. **Large hosts from the start.** The same messages reach a network on a tile and a network on a large
   host. Only the transport under them differs.

---

## 1. The parts

```
  sensors ──►  NIB  ◄── messages ──►  ENDPOINT  ──►  the network
  motors  ◄──       (a transport)     stamps, limits, logs
```

- **The NIB** reads sensors and drives actuators. It turns measurements into events, and events into
  pin changes. It keeps no clock of the network's.
- **The endpoint** is whatever owns the network's steps: the tile controller for a tile, a host daemon for a
  network on a large host (§7). It stamps each arriving event with the step it goes in at, sends the output
  events of each step, and logs both. The log is the truth, and psim can replay it (`docs/24` §7).
- **A transport** carries the messages: a UART, a USB serial port, or a socket (§3).

A message means the same thing whichever endpoint and transport it meets, so a board written for a tile
works on a large host with no change above its transport.

## 2. An event

An event is three bytes, the same in both directions:

| Byte | Field | Range |
|---|---|---|
| 0 | channel | 0 to 255 |
| 1, 2 | neuron, low byte first | 0 to 65,535 |

- **Input and output channels are numbered separately**: input channel 3 and output channel 3 are
  different things.
- An input channel is a sensor's output; the experiment's external populations name the channel they
  listen to (`"channel"`, as today). An output channel is one output population; its number is its
  place in the experiment's list of outputs.
- **No timestamp.** The endpoint stamps an input event on arrival. An output frame says which step its
  events belong to.
- The neuron is 16 bits because a population on a large host can be larger than 256 (a key carries 15 bits of
  neuron). The tile uses the same format: one format is worth more than the byte saved.

## 3. Transports

A **message** is a type byte and a payload of at most 250 bytes. A transport must deliver whole
messages, in order, and say when one is damaged. Three bindings:

| Binding | Framing | Used for |
|---|---|---|
| **Serial** | `frame.h`'s: type, payload, CRC-16/CCITT, COBS, 0x00 between frames | a UART to the tile controller; USB serial to a computer |
| **Socket** | one WebSocket binary message is one protocol message (type, payload); no CRC or COBS, TLS covers it | a relay or a networked board to a host daemon (§7) |
| **Datagram** | reserved: one message a datagram, behind a 4-byte header (session, sequence) | a board straight onto the large host's fabric, later (§7.3) |

**The serial binding's electrical rules:**

- 8 data bits, no parity, 1 stop bit, **1,000,000 baud**. The experiment can name another rate
  (`"baud"`), for a bench with long wires; there is no negotiation.
- 3.3 V logic. A 100 Ω series resistor at each transmitter, a pull-up on each receiver's input.
- Grounds joined; power is not shared. A NIB has its own supply.
- **A board sends nothing on the link before its first `HELLO`.** (An ESP32's boot ROM prints on UART0
  at every reset: use another UART for the link.)

At 1,000,000 baud the serial binding carries 100 bytes a millisecond: about **30 events a 1 ms step**
each way, sustained, after 8 bytes of framing. Bursts above that queue (§5).

## 4. Messages

| Type | Name | Direction | Payload |
|---|---|---|---|
| 0x40 | `HELLO` | NIB → endpoint | §4.1 |
| 0x48 | `WELCOME` | endpoint → NIB | §4.2 |
| 0x41 | `CFG` | endpoint → NIB | input channel (u8), encoder (u8), 8 parameters (i32 each) |
| 0x42 | `ACTCFG` | endpoint → NIB | actuator (u8), kind (u8), output channel (u8), 6 parameters (i32 each) |
| 0x43 | `RUN` | endpoint → NIB | 1 start, 0 stop |
| 0x44 | `EV` | NIB → endpoint | sequence (u8), then events |
| 0x45 | `OUT` | endpoint → NIB | step (u32), events dropped (u8), then events (§4.3) |
| 0x46 | `STATE` | NIB → endpoint | up to 6 measurements (i32 each), for the record |
| 0x47 | `FAULT` | NIB → endpoint | code (u8), detail (u8) |
| 0x49 | `WHO` | endpoint → NIB | empty: stop, and send `HELLO` again (§4.1) |
| 0x4A | `COUNTS` | endpoint → NIB | step (u32), then (output channel (u8), spikes (u16)) for each that fired (§4.3) |
| 0x01 | `TEXT` | both | console bytes |

All numbers are little-endian. A receiver ignores a type it does not know, and trailing payload bytes
it does not expect, so later versions can add both.

**Two levels.** A board says which it is in `HELLO`:

- **Core (level 0):** `HELLO`, `WELCOME`, `WHO`, `RUN`, `EV`, `OUT`, `FAULT`, and the watchdog (§6). The
  board's encoding is fixed in its own firmware: it sends events and takes events, and that is all the
  endpoint needs to know. A core board is small enough to write from this note in an afternoon.
- **Configurable (level 1):** adds `CFG`, `ACTCFG`, `STATE` and `COUNTS`. The experiment file chooses the
  encoders and actuator kinds (`docs/24` §5, §6.3) from those the board says it has.

### 4.1 `HELLO`

A board sends it at boot and once a second until a `WELCOME` comes. It goes back to doing so, with every
actuator safe, when the endpoint sends `WHO` (an endpoint that has just started, or a socket that has just
reconnected, sends one) and when its watchdog fires (§6). So neither side has to be restarted for the other.

| Bytes | Field |
|---|---|
| 1 | protocol version (1) |
| 1 | level (0 core, 1 configurable) |
| 2 | board kind (0 unknown, 1 RP2350 reference, 2 ESP32 reference, 3 an RP2040 on the Pico SDK; others as they come) |
| 2 | firmware version |
| 2 | encoders it has, a bit each (`docs/24` §5's order); 0 at level 0 |
| 2 | actuator kinds it has, a bit each (`docs/24` §6.3's order); 0 at level 0 |
| 1 | number of input channels, I |
| 1 | number of output channels, O |
| 3 × I | each input channel: neurons (u16), kind (u8) |
| 3 × O | each output channel: neurons it can take (u16), kind (u8) |

**Version 1 allows 79 channels on a board, inputs and outputs together**: that is what one `HELLO` holds.
More would need a `HELLO` in parts, which a later version can add.

### 4.2 `WELCOME`

The endpoint's answer. It tells the board the limits it works within, so no board has them compiled in.

| Bytes | Field | Tile | A large host through its daemon |
|---|---|---|---|
| 1 | protocol version the endpoint speaks | 1 | 1 |
| 1 | endpoint kind | 1 tile controller | 2 host daemon |
| 4 | step length, microseconds | 1000 | 200, 500 or 1000 |
| 2 | input events it puts in a step, at most | 64 | §7 |
| 2 | output events it sends for a step, at most | 28 | §5, §7 |
| 2 | steps it handles at once (`batch`) | 1 | the torus's chunk (§7) |
| 2 | watchdog, milliseconds (§6) | from the file (20) | from the file |

**Versions.** The fields of `HELLO` and `WELCOME` listed here keep their places in every later version; new
ones go after them. An endpoint answers with the lower of its own version and the board's, and both then
speak that one. A board that cannot speak the version it is given stops with `FAULT`; an endpoint that will
not speak a board's version answers version 0, and the board stops. `batch` is the number a board should read first: 1 means a spike can come back out a few steps
after it went in; 100 means the loop through the network is a tenth of a second long.

### 4.3 `OUT` and `COUNTS`

- **`OUT`'s step** is the network's own step count, modulo 2^32 (a torus at 0.2 ms steps passes that in ten
  days). A board compares steps by their difference, never by size.
- **One `OUT` holds a whole step**: the endpoint's limit for a step (28 on the tile) is below what a message
  holds (81 events).
- **`OUT`'s dropped byte** is every output spike of that step that is not in the message, wherever it was
  lost: at a node's limit or at the endpoint's (255: that many or more).
- **`COUNTS` follows an `OUT` that dropped any**, and only then. It gives each output channel's true number
  of spikes in that step, which the nodes always know. A motor driven by the difference of two channels'
  counts (`docs/24` §6.3's `pwm`, `servo` and `stepdir`) is therefore exact in a burst too: the board counts
  `OUT`'s events itself in an ordinary step and takes `COUNTS`' numbers in a clipped one. A core board may
  ignore it.

## 5. Limits and what happens at them

| Limit | Value | When it is passed |
|---|---|---|
| Channels a board has | 79, inputs and outputs together (§4.1); numbered 0 to 255 | — |
| Neurons a channel has | 65,535 (a tile population: 4,096) | an event for a neuron the population lacks is counted and dropped |
| External populations (inputs) a tile experiment has | 16, of up to 4,096 neurons each | psload refuses |
| Output populations a tile experiment has | 16 | psload refuses |
| Input events a step, at the endpoint | 64 (tile) | the rest wait, in order, and are stamped with the step they do go in at |
| Input events waiting | 2,048 (tile) | new ones are dropped and counted |
| Output events a step, from one tile node | 32 | the rest are dropped and counted; the node's counts stay exact |
| Output events a step, at the endpoint | 28 (tile); in a step that has more, 25 less the number of outputs that fired | the rest are dropped; `OUT` says how many and `COUNTS` gives the true counts (§4.3) |
| Events a step the serial link carries | about 30 | the sender's queue grows; see below |

**Inputs can wait; outputs cannot.** A late input spike is still a spike, and the log records when it
really went in. An output event sent late would move a motor at the wrong time, so an endpoint never
queues output behind the link: if one step's `OUT` (with `batch` over 1, one chunk's run of them) has not
left when the next is ready, what is left of the older is dropped and counted. Within a chunk the frames
go out in order, as fast as the transport takes them.

**So a step's output is no more than the link carries in a step.** The tile's link carries 100 bytes in its
step of 1 ms, and the controller keeps a step's messages to 96: an `OUT` of 28 events (95 bytes on the wire), or,
in a step with more events than that or with any a node left out, an `OUT` of fewer and the step's `COUNTS` (an
`OUT` of k events is 11 + 3 k bytes and a `COUNTS` of c outputs 10 + 3 c: 25 − c events, so 24 beside one
output's count and 9 beside all sixteen). Every step's `OUT` has then left before the next is ready. (`WELCOME` and `RUN`,
which come now and then, are not in the 96: in steps that are full they put the output a quarter of a
millisecond behind for a few steps.) The limit was 64 events at first, an `OUT` that took 2 ms: the step after such a one lost its
`OUT` (seen on the tile, 2026-12-29). What is said above about waiting output still holds, for a link that
stalls: a waiting `OUT` is dropped when a newer one comes, and of waiting `COUNTS` the newest is kept, so a
board may get a `COUNTS` for a step whose `OUT` it did not.

**Every drop is counted and shown** (`@env live` on the tile; a status field on the host daemon), and a run with any
is marked, as a late spike marks a run today.

## 6. Timing and the watchdog

- **`EV`:** a board sends events as soon as it has them, and holds one back no more than a step's
  length to share a frame.
- **`OUT`:** an endpoint with `batch` 1 sends one `OUT` for every step, empty or not, as soon as that
  step's output spikes are in. It is the board's only clock: where steps begin, and that the network is
  alive. An endpoint with a larger `batch` sends each step's `OUT` in step order when the chunk is
  done, and an empty one for the chunk's last step if it had none.
- **Watchdog:** if no `OUT` arrives for the `WELCOME`'s watchdog time while running, the board puts
  every actuator in its safe state and sends `FAULT`. An endpoint with a large `batch` gives a
  watchdog time longer than its chunks. This is a rule of the protocol, at both levels: a board that
  drives anything must have it.
- **The delays on the tile** stay as they are: an input event that arrives in step G goes in at step G + 2,
  so 1 to 2 steps after it arrives (`docs/24` §6.1); a step's `OUT` leaves 2 steps after the spikes.

## 7. The two endpoints

### 7.1 The tile controller

As `docs/24`, with these changes (built in step P1, experiment level 12):

- `EV` events are 3 bytes; the controller refuses a neuron its population lacks, as before.
- **An external population has up to 4,096 neurons**, as any population (255 before: its size was a byte of
  the experiment's `EXTPOP` record, which now keeps the high byte in its second word). More than 255 only
  with a live world or with none: a world that makes a population's spikes itself numbers its neurons in 8
  bits, and psload and the node refuse the pair.
- **The path to the nodes widens with them.** `SPK_IN2` replaces `SPK_IN`: a spike is its population and a
  16-bit neuron, 3 bytes, for a world's, a replay's and the NIB's alike. So the most NIB spikes that go in a
  step falls from 96 to 64: a node's must fit one frame (4 + 3 × (64 + 16) = 244 bytes of 250). 64,000
  events a second is still twice what the serial link carries.
- **Nodes report output spikes as well as counts.** `SPK_OUT2` replaces `SPK_OUT`: the step, each output's
  count (16 bits), and for a live world the spikes themselves, at most 32 a node a step, in the order of
  output and neuron. Between a node and the controller a spike is two bytes, the output in the top 4 bits
  and the neuron in the other 12 (16 outputs and 4,096 neurons fit exactly). The node reads them from the
  step's spike masks, which it keeps anyway, so they take none of its RAM. This is the tile's own frame,
  not the event of §2. The counts feed the scripted worlds (cart-pole and the rest) as before, and `COUNTS`
  in a clipped step.
- **The controller sends one `OUT` a step**, with the spikes in the order of node, output and neuron, 28 at
  most (§5), so that the order does not depend on which node's frame came first. It sends first and logs after,
  once the next step's inputs have left too: a print can wait for the host, and the board takes its timing
  from `OUT`.
- **A live world's `latency_out` is 2 or 3** (the tools and the node refuse another): the controller keeps
  the nodes' output spikes for that long.
- The experiment's `outputs` list takes up to 16 names for a live world; its order gives the output
  channels. Any other world keeps its limit of 4.
- The log gains `@out T channel neuron ...` in place of `@act`, in `@ev`'s form, and `@outn T dropped
  channel count ...` for a step whose spikes did not all go (what `COUNTS` says). `tools/nib/fake.py` checks
  both against what the tile recorded.
- The controller and the nodes must both be at level 12: the two frames between them changed, for every
  world and replay, and neither side takes any notice of the old ones.
- The controller keeps 2,048 events waiting, not 4,096: its RAM is nearly full as well (7.5 KiB free).

**The controller as an endpoint** (built in step P2, tested in psim; the UART under it is P3):

- It answers `HELLO` with `WELCOME`: the lower of the two versions (0 to a board of version 0), endpoint 1, a
  step of 1,000 us, 64 events in and 28 out a step, `batch` 1, a watchdog of 20 ms. The watchdog's time is a
  constant until an experiment can say it (the `nib` field, with level 1).
- `RUN 1` as a live world's run begins, and at once to a board whose `HELLO` comes in the middle of one;
  `RUN 0` as it ends, is stopped, or is replaced by a new start. A run that begins with no board known sends
  `WHO` (a board welcomed before the controller restarted is waiting for a `RUN` that would never come).
- A welcomed board that is sent an `OUT` with no `RUN` before it takes the run as on (a `RUN 1` damaged on the
  wire must not cost the whole run).
- It takes `EV` only from a board it has welcomed (others are counted and dropped). It counts `EV` messages
  and those their sequence shows were lost, and logs `FAULT` (`@nibf step code
  detail`), `STATE` (`@nibst`) and the board's `HELLO` (`@nib hello ...`); `!env` has a line for the board.
- `!nib who` sends `WHO`.
- A board whose link comes back after its watchdog fired says `HELLO` once a second, so it is running again
  within a second of the link's return.

### 7.2 A host daemon, for a network on a large host

The host daemon already puts spikes into a running network's external populations (its input call,
"as soon as they can land") and already streams a network's spikes (the stream's `spikes` events). The
endpoint is a thin layer over those two:

- **A board attaches to one network**, by name, as the signed-in person or with an application token,
  over the socket binding (`wss://…/nib?network=NAME`, on the daemon). The network must be one that
  person may change.
- **A board without a network stack** hangs off a computer by USB serial; a small relay
  (`pspinn nib --daemon URL --network NAME`) passes messages between the two bindings and adds
  nothing. An ESP32 or a Pico 2 W can open the socket itself.
- `EV` events become live input rows for the network's next step that can still take them; `OUT`
  events come from the output populations' spikes of each chunk. Channels map as on the tile: an
  external population's `channel`, and the place in the network's `outputs` list.
- **The host daemon's record is already the replayable one** (its read-out of a run's inputs gives the merged rows a psim
  replay needs), so nothing new is logged.

**The cost is the chunk.** The host daemon runs a torus in chunks of a tenth of a second at the usual pace (100
steps of 1 ms), and input and output cross at chunk edges. So through the host daemon the loop from sensor to
actuator is 100 to 200 ms, against 5 to 7 ms on the tile. That is right for a network that listens or
watches (speech, a picture, a slow control) and wrong for a pole on a cart. `WELCOME`'s `batch` tells
the board which it has. Shorter chunks for a torus with a board attached would bring it down at some
cost in overhead; how far is to be measured, not guessed.

### 7.3 Later: straight to the large host

For a fast loop on a large host, the board's events must reach its kernel without passing the daemon: a
datagram on the fabric, stamped by the kernel as the tile controller stamps, with the daemon setting the
session up and collecting the kernel's log. The messages and limits above are written so that this is a
third transport and a third endpoint kind and no change to a board's code above its transport. It is
not planned in detail here; it needs the kernel to take input between steps, which it does not today.

## 8. The reference library

One portable C library, `nib/`, in integer arithmetic, with no allocation:

| Part | Holds |
|---|---|
| `nib_core` | the serial framing, `HELLO` and `WELCOME`, `EV` batching, `OUT` parsing, the watchdog, counters. All a core board needs. **Built** (`nib/nib_core.c`: about 200 lines, 1.6 KB of code on an RP2350, 0.6 KB of RAM), with the controller's half in `env.c` (`env_nib_message`). |
| `nib_codec` | the encoders and actuator kinds of `docs/24` (shared with psim, as decided there), `CFG` and `ACTCFG`. Level 1. |
| a port | four calls: send bytes, receive bytes, microseconds now, and pin access. |

**The two boards are Adafruit Feathers** (2026-12-23): a Feather RP2350 for the reference, in place of
`docs/24`'s Pico 2, and a Feather ESP32. Both have the same header, so one wiring, and one set of add-on
boards for motors and sensors, serves either; the link is on the header's RX and TX pins on both. The
RP2350's rule from `docs/24` still holds (erratum E9: every input uses a pull-up).

Ports: the Pico SDK (`nib/pico`: the Feather RP2350, and an RP2040 such as the YD-RP2040 or a Pico, which the
core level suits as well: it needs no floating point) and ESP-IDF (the Feather ESP32). The library
also builds as an Arduino library, which covers both chips. A host build runs the same code against the
controller's in psim, so the protocol is tested end to end before a board exists.

## 9. Order of work

| | Step | Passes when |
|---|---|---|
| P1 | Events of 3 bytes (`SPK_IN` widened, 64 a step) and output events in psim and the controller; nodes send output spikes; `fake.py` reads `@out` | the host suite; a tile run replays identically, inputs and outputs |
| P2 | `nib_core`, host build, against the controller's code in psim | `HELLO`, `WELCOME`, `EV`, `OUT`, the watchdog, every limit of §5 |
| P3 | The Pico SDK port on the wire (`docs/24`'s I3 and I4). Done 2026-12-29 with a YD-RP2040 (the test log) | 10 min with no bad frame; the loopback delay on a scope |
| P4 | The host daemon's endpoint and the relay | the same board, unchanged, drives a network on a large host; a psim replay of the daemon's record is identical |
| P5 | The ESP32 port | P3's test on an ESP32 |
| P6 | `nib_codec`, level 1 | `docs/24`'s I5 to I7 |

P1 and P2 need no new parts. P4 changes the large host (its daemon), and follows the rules for
changes there.

## 10. Open

- **The ESP32 port's board** is an Adafruit Feather ESP32 (2026-12-23), with the link on the header's RX
  and TX pins, which are not the UART the boot ROM prints on. Which Feather (the original ESP32, the V2 or
  the S3: their pin numbers differ) is settled when one is on the bench; none is now, so the port will
  compile and stay untested until then (P5).
- **Shorter chunks on the host daemon for a torus with a board** (§7.2): what they cost, and the shortest worth
  offering.
- **The datagram binding** (§7.3): only its place is kept.
