# Steel Worker (steelwkr) sound program for the dsnd engine

Today `steelwkr` has no entry in `BOARDS`, so `gen_mra.py` falls back to `invaders_board_key()`. It gets the
`invaders:taito` program and index 1 byte 2 = `0x09` (S_TAITO | S_DS_BOARD). Steel Worker's sounds have nothing to do
with Space Invaders, so it plays the wrong sounds.

This patch adds its own program:

- `tools/dsnd_steelwkr.py` (new): the board program, engine key `8080bw:steelwkr`.
- `tools/dsnd_boards.py`: imports it and adds `"8080bw:steelwkr": steelwkr` to `BOARDS`.
- `tools/gen_mra.py`: comment only. `dsnd_key()` now finds `8080bw:steelwkr` in `BOARDS`, so the invaders fallback is
  skipped and `S_DS_BOARD` is no longer set. Byte 2 becomes `0x01`, so the engine reads the raw latches: LATCH1 = port 3,
  LATCH2 = port 5.
- `releases/Steel Worker.mra`: index 1 byte 2 `09` -> `01`, and index 5 = the new program (430 instructions, worst
  sample 276 budget units).

Apply it with `git apply steelwkr_sound.patch` on `main` (91a5ab2). It applies cleanly.

About the MRA: your master tools (`dsnd.py`, `mra_tidy.py`) and the MAME tree aren't in the public repos, so I couldn't
run `gen_mra.py` end to end. I assembled the program with the last public `tools/dsnd.py` (from before 998b35e), which
rebuilds the current `invaders:taito` index 5 byte for byte. Then I put it into the MRA in the same row format and
changed byte 2. Please run `gen_mra.py ... steelwkr` with your master tools to be sure.

## Port map (from the ROM: 1.36 ... 8.41, z80dasm; RAM 2016 / 2017 = port 3 / 5 shadows, set 0557 / clear 0550)

| Bit | Code | Game event | Sound (model) |
|---|---|---|---|
| P3 D0 + D1 | 0B28 -> 1368 sets both; 13A3 clears (mask 1B) after the first landing pulse | worker falls | steady 2585 Hz tone (D0) + 690-2300 Hz warble, exponential pitch, 0.16 s cycle, starts at the top (D1); the warble is muted while D3 is high |
| P3 D2 | 023A -> 1570: set, ~7 ms delay loop, clear, OUT 6 | periodic (~222 frames at first, then shorter) | noise burst: LFSR noise through 1-pole LPs at 150 / 800 / 4000 Hz, level ramps linearly to 0 over 0.95 s, restarts on each strobe |
| P3 D3 | 13D1 with RAM 20D0 = 0 -> 1394 (D = 08); loop 0B73: 9 pulses, 5 frames on / 10 off | after a fall (1333 clears 20D0 on the way down) | landing / death whistle: free-running linear sweep 2190 -> 250 Hz, every 0.19 s, fundamental + 2nd harmonic (0.4); VCA held while D3 is high, then decays as e^(-t/0.28 s) through a 0.355 threshold |
| P3 D4 | 13D1 with 20D0 != 0 -> 1396 (D = 10), same loop | worker reaches the goal (0AF6 -> 0B73) | goal beeps: 960 Hz square, on while D4 is high, 8 kHz LP |
| P3 D5 | init | sound enable (attract mode is silent) | master gate, 5 ms |
| P5 D1-D3 | 1309 set / 131E clear (all three together), 23 frames on / 5 off | walking | drone: 75.6 Hz; pulse (62 % duty) + square at 2f + rising ramp; HP 100 Hz, 2 x LP 330 Hz (fitted to the period-averaged recording waveform) |
| P5 D5 | | cocktail flip | not sound |

Two notes on the bit roles:
- **The whistle is D3 and the beeps are D4, not the other way round.** The fall path (0B28 -> 1368 -> 0B2B -> 1333)
  zeroes 20D0, so the pulse loop that follows always uses D3. Both videos show a fall followed by the sweeping whistle,
  and a goal followed by the tone pulses. In the Verilator sim, walking off the first girder gives the same port
  writes: D0 + D1 at frame 1926, then D3 pulses.
- In both recordings the walking drone keeps going during the fall and stops at the first landing pulse. In the MAME
  ROM 1382 clears port 5 at the fall start. The program just follows the port bits either way.

## Measurements: Hamster Arcade Archives (line level), and how close the model gets

Reference: https://www.youtube.com/watch?v=_WJCV5_ZjIQ

Engine-only Verilator bench (`dsnd_engine.sv`, the same events the game writes), measured with the same scripts as the
reference:

| Sound | Reference (timestamp) | Hamster | Sim |
|---|---|---|---|
| Drone | 9.4 s | 75.6 Hz, -17.2 dBFS RMS; h2..h6 -6 / -15 / -13 / -26 / -21 dB | 75.6 Hz, -17.2 dBFS; -3 / -13 / -12 / -22 / -18 dB |
| Drone timing | 8.6-12 s | 0.40 s on / 0.067 s off (game timing) | 23 / 5 frames (port writes) |
| Noise burst | 17.68 s, 205.08 s | -14 / -14 / -16 / -17 / -18 dBFS per 0.1 s (drone underneath at -22); band shape relative to 120-250 Hz: -2 -1 0 -3 -8 -14 -22 -36 dB (20 Hz-8 kHz octaves); ends ~0.95 s | -15 / -14 / -17 / -19 / -16; -3 -2 0 -2 -9 -16 -25 -36 dB |
| Goal beeps (D4) | 206.5-208.6 s, 49.3-51.6 s | 959 Hz, -20.8 dBFS, odd harmonics -9 / -16 / -19 dB, 0.088 s on, every 0.265 s | 960 Hz, -20.8 dBFS, -10 / -15 / -19 dB, 0.086 s |
| Whistle sweep (D3) | 178.4-180.9 s | period 0.192 s; f at 0 / 40 / 80 / 120 / 160 ms = 2188 / 1772 / 1345 / 920 / 478 Hz; 2nd harmonic -8 dB | 0.190 s; 2153 / 1746 / 1339 / 929 / 519 Hz; -8 dB |
| Whistle envelope | last pulse 180.49 s | hold -11.0 dBFS; after pulse start, at 0.13 / 0.17 / 0.27 / 0.31 / 0.35 / 0.37 s: -2 / -5 / -11 / -15 / -26 / -40 dB | -11.0; -2 / -5 / -12 / -17 / -27 / -48 dB |
| Fall tone + warble (D0 / D1) | 178.08-178.39 s | tone 2584.9 Hz, tone 1.5 dB above warble, total -11.4 dBFS (incl. drone); warble 690-2300 Hz, 0.16 s cycle | 2585.1 Hz, 1.5 dB, -11.6 dBFS; 694-2244 Hz, 0.16 s |

Relative mix (Hamster, RMS): whistle -11, fall tone -14.2 / warble -15.7, noise about -15 at its start, drone -18,
beeps -20.8 dBFS. The program uses these levels directly; the loudest single sound peaks at about 0.4 of full scale.

## Cross-check: real PCB (microphone recording)

Reference: https://www.youtube.com/watch?v=YxmwwMvw5LA ("スチールワーカー (Steel Worker)", channel Chack'n). The
description says it is a real PCB; the 15.6 kHz flyback whine shows it was recorded with a microphone, so its pitches
and timing can be trusted but its tone colour and levels can't.

- **Confirmed on the real board:** the bit roles. A fall at 130.7-131.9 s, and another at 188.6 s, gives a short
  warble + high tone and then the whistle sweeps every 0.19 s, pulsed every 0.264 s. Every goal (28 s, 54 s, 78 s ...)
  gives 9 tone pulses every 0.264 s, about 0.09 s each, around 975 Hz (the 2nd harmonic is loudest in that recording).
  The drone is 74.3-74.9 Hz with a 0.465 s walk cycle. The noise burst is there too (187.55 s).
- **Different on the real board:** its oscillators run lower than Hamster's. The whistle sweeps from about
  1700 Hz to 250 Hz; the warble is about 650-2030 Hz with a 0.135 s cycle; the fall's high tone shows as about
  5.0 kHz (possibly the 2nd harmonic of about 2.5 kHz); the noise burst lasts about 0.7 s. The goal tones are much
  quieter there (about 13 dB under the drone, against about 2 dB in Hamster).

  The program keeps the Hamster numbers because that recording is clean and line-level. If you would rather follow the
  real board, change these constants at the top of `dsnd_steelwkr.py`: `S_HI` (2190 -> ~1700), `W_LO` / `W_HI` /
  `W_T`, `N_T` (0.95 -> ~0.7) and `A_BEEP`.

## What is confirmed and what is a guess

- Confirmed by both recordings and the ROM: which events use which bits (D3 = whistle after a fall, D4 = goal beeps,
  D0 + D1 = the fall sound, D2 = noise, P5 D1-D3 = drone), all the timing (the game times it), the drone pitch and
  waveform, the noise spectrum and length, the beep pitch, the whistle sweep law and envelope, and the fall tone and
  warble pitches.
- Guesses:
  - D0 = steady tone and D1 = warble. The game always sets both together, so they can't be told apart.
  - The warble restarting at the top of its sweep when D1 rises (seen once at 178.08 s), and the whistle sweep
    free-running (the video's first sweep starts mid-sweep).
  - Muting the warble while D3 is high (the first whistle sweep cuts it off in the video).
  - D5 as the sound enable (it is set at game start and attract mode is silent).
  - Not modelled: the ±75 Hz sidebands on the fall tone in the Hamster audio (the drone modulating it there).

## Files

- The program itself is `tools/dsnd_steelwkr.py`, registered in `tools/dsnd_boards.py`; `releases/Steel Worker.mra`
  carries it in index 5.
- The reference clips (Hamster Arcade Archives and the real-PCB video) are not committed here, since they are
  cuts of other people's recordings. Alan can send them separately; the source times are given above.
- `sim/engine_*.wav`: the program on the engine alone, driven with the game's port timing (the same Verilator
  `dsnd_engine.sv` as the core).
- `sim/game_*.wav`: the full core in Verilator (Multi8080 port of this core, the real Steel Worker ROM), 2500
  frames: walking drone, the noise strobes, and at frame 1926 the walk off the first girder (fall, then 9 whistle
  pulses). Its loudest peak is -1.8 dBFS (a noise burst over the drone), with no clipping. The drone is at about
  -17 dBFS between events. After the last whistle pulse there are about 3.6 s of silence before the next life; that is the game, not the program.
