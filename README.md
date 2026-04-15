# MrBob Firmware

Fresh local-first assistant scaffold for the ESP32-S3 2.8-inch touch board.

## Current Focus

This branch starts from a clean slate and prioritizes:

- local intent routing before any Home Assistant fallback
- push-to-talk command handling so actions do not fire too eagerly
- Home Assistant STT -> conversation -> TTS when configured
- predictable cancel and stop handling
- a small assistant state machine we can grow safely
- a real on-device ESP-SR command path when built with an SR partition
- a serial-driven harness for debug and fallback testing
- small persistent local storage for notes and cached summaries

## Local Phrase Coverage

The current scaffold recognizes these local intents:

- Cancel: `cancel`, `stop`, `nevermind`, `never mind`, `forget it`
- Repeat: `repeat`, `repeat that`, `say that again`
- Status: `status`, `system status`, `wifi status`, `battery status`
- Voice-session commands: `start recording`, `save note`, `show today`, `show tasks`, `sync now`

Open a voice session with a short BOOT press, then speak bare commands like:

- `show tasks`
- `show today`
- `save note buy batteries`

`save note` now supports a follow-up capture flow in the text harness:

- `save note`
- `buy oat milk`

## How To Exercise It

### On-Device Speech Mode

Build with an ESP-SR partition such as `PartitionScheme=esp_sr_16`.

If `secrets.h` is not configured, short-press BOOT opens the local fixed-phrase session.

If `secrets.h` is configured for Home Assistant, short-press BOOT captures live audio, sends it to HA STT, routes the transcript locally first, then falls back to HA conversation and HA TTS when needed.

The local fixed-phrase SR table includes:

- direct cancel phrases such as `nevermind`
- bare commands such as `show tasks`, `show today`, `save note`, and `sync now`
- push-to-talk flow triggered by a short BOOT press

### Home Assistant Setup

1. Copy `secrets.example.h` to `secrets.h`.
2. Set at least:
   - `HA_BASE_URL`
   - `HA_ACCESS_TOKEN`
   - `HA_STT_PROVIDER`
3. For spoken replies also set:
   - `HA_TTS_ENGINE_ID`
4. Optional:
   - `HA_LANGUAGE`
   - `HA_AGENT_ID`

### Serial Harness

1. Flash the sketch.
2. Open Serial Monitor at `115200`.
3. Type `:listen` to simulate a BOOT press.
4. Then type phrases such as:
   - `show tasks`
   - `show today`
   - `save note buy batteries`
   - `save note` then `call mom tomorrow`
   - `status`
   - `nevermind`
5. Optional debug seeding for local cache tests:
   - `:today Vet at 4 PM`
   - `:tasks Replace encoder; test mic array`
   - `:status`
   - `:ha`
   - `:speech`

The serial harness is still useful for debugging follow-up note capture and cache behavior even when local speech is enabled.

## Next Steps

- tune the microphone and codec path for faster HA capture starts
- add UI affordances for transcript / HA connection status
- add richer cached local data providers for today/tasks/notes
- expand Settings so HA URL/token/provider can be edited on-device
