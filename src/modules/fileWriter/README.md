The fileWriter module logs pipeline data to binary files in real time without slowing the pipeline down.

writeHistograms:

initialize(path) creates (or truncates) the file and allocates a ring of 32 record slots once (about 6.5 MB). start() starts a background writer thread. tryWrite(buffer) copies a READY or HELD histogram_buffer into a free slot and returns immediately, so the parent program can queue the histogram pair right away; the writer thread drains the slots to disk. If every slot is full, tryWrite returns false and counts a drop (droppedCount()) instead of waiting on the disk. stop() writes everything still queued, joins the thread, syncs and closes the file.

Only the ring of slots is shared between the threads, so the evt21Streamer -> histograms pipeline stays single threaded. A write error in the writer thread is rethrown by the next tryWrite().

File layout: no file header, just back to back 204,808 byte records in native byte order (little endian on Jetson): uint64_t time_high_start (decoded TIME_HIGH the window began at) followed by the 320x320 int16_t histogram, row major. In Python:

    np.fromfile(path, dtype=[('t', '<u8'), ('hist', '<i2', (320, 320))])

Consecutive pairs from dequeueHistogramPair() overlap, so write only the newer histogram of each pair (and the older one of the first pair) to log every window once.

writeFlows:

Identical to writeHistograms, but logs optic flow: tryWrite(flow, time_high) copies a flow_field and optic_flow::getTimeHigh() into a free slot. The ring has 8 slots (about 9.2 MB), not 32, because one flow_field is about 1.15 MB at a dense 11x11 grid. Logging every window would be about 450 MB/s (390 windows/s x 1.15 MB), so log only some windows.

File layout: no file header, back to back flow_records in native byte order, written straight from memory, so the compiler's padding is included (static_asserts in writeFlows.h fail the build if the layout changes). One record (24 + GRID_HEIGHT x GRID_WIDTH x 12 bytes: 1,153,224 at a dense 11x11 grid):

    offset  0  uint64  time_high        optic_flow::getTimeHigh() (newer window start + 40)
    offset  8  uint64  time_high_start  flow_field: older window start
    offset 16  uint64  time_high_end    flow_field: newer window end (equals time_high)
    offset 24  GRID_HEIGHT x GRID_WIDTH flow_patches, row major, 12 bytes each:
               0  float[2]  flow (px/s, x right, y down)
               8  bool      valid
               9  3 bytes padding

In Python (G = GRID_WIDTH = GRID_HEIGHT: 310 for PATCH_WIDTH 11, 318 for 3, at GRID_STRIDE 1; grid point (gy, gx) is centred on pixel
(gy + PATCH_RADIUS, gx + PATCH_RADIUS) at stride 1):

    patch = np.dtype({'names': ['flow', 'valid'], 'formats': [('<f4', 2), '?'],
                      'offsets': [0, 8], 'itemsize': 12})
    record = np.dtype({'names': ['t', 't_start', 't_end', 'patches'],
                       'formats': ['<u8', '<u8', '<u8', (patch, (G, G))],
                       'offsets': [0, 8, 16, 24], 'itemsize': 24 + G * G * 12})
    flows = np.fromfile(path, dtype=record)

writeEVT21:

Same system, for raw camera buffers: tryWrite(buffer, word_count) copies one EVT2.1 buffer from Evt21Streamer (getBuffer() and wordCount()) into a free slot, so the buffer can be released straight away. The ring has 128 slots of 4,096 words (4 MB): about 0.13 s of buffers at the densest (~1 ms of camera time per buffer), seconds in a static scene. A word_count above 4,096 throws std::invalid_argument.

File layout: no header and no per-buffer framing, just the EVT2.1 words of every buffer back to back (uint64, little endian): a raw EVT2.1 recording like write_evt21_to_file's log.raw, which Evt21StreamerFromFile replays. A dropped buffer shows up as a TIME_HIGH jump. In Python:

    words = np.fromfile(path, dtype='<u8')

writeIMU:

Same system, for IMU samples: tryWrite(gyro, accel) copies one gyro_sample and one accel_sample (imu_mavlink gets both from the same HIGHRES_IMU message) into a free slot. The ring has 1,024 slots of 64 bytes (64 KB, ~3 s at ~320 Hz).

File layout: no file header, back to back 64-byte records in native byte order, written straight from memory with the padding (static_asserts in writeIMU.h fail the build if the layout changes):

    offset  0  gyro_sample   float x, y, z (rad/s) at 0, 4, 8; padding; uint64 t_us at 16; uint64 host_time_ns at 24
    offset 32  accel_sample  float x, y, z (m/s^2), same layout

t_us is the sample time in the IMU's clock (PX4: microseconds since its boot), host_time_ns is CLOCK_MONOTONIC on the Jetson when it arrived. Body frame FRD. In Python:

    sample = np.dtype({'names': ['x', 'y', 'z', 't_us', 'host_time_ns'],
                       'formats': ['<f4', '<f4', '<f4', '<u8', '<u8'],
                       'offsets': [0, 4, 8, 16, 24], 'itemsize': 32})
    imu = np.fromfile(path, dtype=[('gyro', sample), ('accel', sample)])
