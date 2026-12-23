# Capturing HDA playback on the ARM64 Fusion test VM

Build the diagnostic VMM with `HDA_CAPTURE=1 bash /ws/scripts/build_vmm.sh` in the builder before packing the EFI image. The normal build excludes the capture code. Use a dedicated 128 MiB flat test disk as the third Linux hard disk. Its first 16 bytes must be ASCII `CHIMERA_PCM_CAP` followed by NUL. The diagnostic build overwrites this disk from byte 4096. Never attach a disk containing user data for this purpose.

Check for `[HDA] tap ready` and the intended Windows disk at `/dev/sdb`. After playback, wait for the recording to flush and shut down normally before detaching. The single producer queue holds 4096 records and flushes in batches of 64. The final incomplete batch is omitted. Recording stops at disk capacity. Sequence gaps indicate lost records.

Decode a local reference and analyze the raw recording with Python, NumPy and SciPy.

```sh
ffmpeg -i sample.mov -vn -ar 48000 -ac 2 -c:a pcm_s16le reference.wav
python3 tests/hda_analyze.py pcm-test.raw reference.wav captured_sample
```

Each little-endian 1024-byte record has a monotonic timestamp in ns, eight signed 32-bit fields and up to 246 stereo S16 frames. Fields are type, frame count, ALSA delay, available frames, result, maximum BCIS acknowledgement time in microseconds for the tick, cumulative uncleared IOC count, and sequence. Type 1 records guest frames and uses the result field for LPIB. Type 2 records accepted writes and uses a negative result for errors. Negative types continue the preceding transfer. Historical type 3 marks a bridge insertion. Delay and availability are sampled immediately before writes. BCIS timing measures interrupt service, not buffer contents.

The `_bdl.wav` and `_hda.wav` files contain all recorded input and accepted output respectively. The `_clip.wav` file uses the overlap from a global correlation estimate. Inspect the local lags before interpreting aligned differences. Zero runs, exact repeats and large steps are indicators, not proof of an audible glitch. This tap ends at ALSA and does not measure the final analog speaker signal.
