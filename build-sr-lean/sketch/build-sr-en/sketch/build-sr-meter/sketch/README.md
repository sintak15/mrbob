#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\build-sr-en\\sketch\\build-sr-meter\\sketch\\README.md"
#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\build-sr-meter\\sketch\\README.md"
#line 1 "C:\\Users\\justi\\Documents\\Arduino\\mrbob\\README.md"
# MrBob Firmware

Fresh local-first assistant scaffold for the ESP32-S3 2.8-inch touch board.

## Current Focus

This branch starts from a clean slate and prioritizes:

- local intent routing before any Home Assistant fallback
- wake-gated command handling so actions do not fire too eagerly
- predictable cancel and stop handling
- a small assistant state machine we can grow safely
- a real on-device ESP-SR command path when built with an SR partition
- a serial-driven harness for debug and fallback testing
- small persistent local storage for notes and cached summaries

## Local Phrase Coverage

The current scaffold recognizes these local intents:

- Wake: `mr bob`, `mister bob`, `hey bob`
- Cancel: `cancel`, `stop`, `nevermind`, `never mind`, `forget it`
- Repeat: `repeat`, `repeat that`, `say that again`
- Status: `status`, `system status`, `wifi status`, `battery status`
- Wake-scoped commands: `start recording`, `save note`, `show today`, `show tasks`, `sync now`

Wake-scoped commands can be spoken in either of these forms:

- `mr bob show tasks`
- `mr bob` followed by `show tasks` within the wake session window

`save note` now supports a follow-up capture flow in the text harness:

- `mr bob save note`
- `buy oat milk`

## How To Exercise It

### On-Device Speech Mode

Build with an ESP-SR partition such as `PartitionScheme=esp_sr_16`.

Recognized phrases are routed directly into the local assistant runtime. The current SR table includes:

- wake phrases such as `mr bob`
- direct cancel phrases such as `nevermind`
- combined phrases such as `mr bob show tasks`, `mr bob sync now`, and `mr bob save note`

### Serial Harness

1. Flash the sketch.
2. Open Serial Monitor at `115200`.
3. Type phrases such as:
   - `mr bob`
   - `show tasks`
   - `mr bob show tasks`
   - `mr bob save note buy batteries`
   - `mr bob save note` then `call mom tomorrow`
   - `status`
   - `nevermind`
4. Optional debug seeding for local cache tests:
   - `:today Vet at 4 PM`
   - `:tasks Replace encoder; test mic array`
   - `:status`
   - `:speech`

The serial harness is still useful for debugging follow-up note capture and cache behavior even when local speech is enabled.

## Next Steps

- tune the microphone and codec path for reliable on-device SR
- expand the local SR phrase set carefully without hurting recognition accuracy
- add a local speech-to-text path for follow-up note content
- add richer cached local data providers for today/tasks/notes
- reach out to Home Assistant only when local routing cannot satisfy the request
