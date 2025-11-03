#!/usr/bin/env python
# -*- coding: utf-8 -*-

"""
Raw thermal data printer with configurable time interval or FPS
"""

from uvctypes import *
import time
import numpy as np
import argparse

try:
    from queue import Queue
except ImportError:
    from Queue import Queue

BUF_SIZE = 2
q = Queue(BUF_SIZE)


def py_frame_callback(frame, userptr):
    """Callback function to capture raw thermal frames"""
    array_pointer = cast(frame.contents.data, POINTER(c_uint16 * (frame.contents.width * frame.contents.height)))
    data = np.frombuffer(
        array_pointer.contents, dtype=np.dtype(np.uint16)
    ).reshape(
        frame.contents.height, frame.contents.width
    )

    if frame.contents.data_bytes != (2 * frame.contents.width * frame.contents.height):
        return

    if not q.full():
        q.put(data)


PTR_PY_FRAME_CALLBACK = CFUNCTYPE(None, POINTER(uvc_frame), c_void_p)(py_frame_callback)


def print_raw_data(data, frame_count, timestamp):
    """Print raw thermal data statistics"""
    print("\n" + "=" * 60)
    print(f"Frame #{frame_count} | Timestamp: {timestamp:.3f}s")
    print("=" * 60)
    print(f"Shape: {data.shape}")
    print(f"Data type: {data.dtype}")
    print(f"Min value: {np.min(data)}")
    print(f"Max value: {np.max(data)}")
    print(f"Mean value: {np.mean(data):.2f}")
    print(f"Std dev: {np.std(data):.2f}")
    print(f"\nSample data (top-left 5x5 pixels):")
    print(data[:5, :5])
    print("=" * 60)


def main():
    parser = argparse.ArgumentParser(description='Print raw thermal camera data at specified intervals')
    parser.add_argument('--fps', type=float, default=None, help='Frames per second (e.g., 1.0 for 1 FPS)')
    parser.add_argument('--interval', type=float, default=None,
                        help='Time interval in seconds (e.g., 2.0 for every 2 seconds)')
    parser.add_argument('--frames', type=int, default=None, help='Number of frames to capture (default: infinite)')
    parser.add_argument('--save', type=str, default=None, help='Save raw data to file prefix (e.g., "thermal_data")')

    args = parser.parse_args()

    # Determine time interval
    if args.fps is not None:
        time_interval = 1.0 / args.fps
        print(f"Capturing at {args.fps} FPS (interval: {time_interval:.3f}s)")
    elif args.interval is not None:
        time_interval = args.interval
        print(f"Capturing every {time_interval:.3f} seconds")
    else:
        time_interval = 1.0  # Default: 1 second
        print(f"Using default interval: {time_interval:.3f} seconds")

    # Initialize UVC context
    ctx = POINTER(uvc_context)()
    dev = POINTER(uvc_device)()
    devh = POINTER(uvc_device_handle)()
    ctrl = uvc_stream_ctrl()

    res = libuvc.uvc_init(byref(ctx), 0)
    if res < 0:
        print("uvc_init error")
        exit(1)

    try:
        res = libuvc.uvc_find_device(ctx, byref(dev), PT_USB_VID, PT_USB_PID, 0)
        if res < 0:
            print("uvc_find_device error")
            exit(1)

        try:
            res = libuvc.uvc_open(dev, byref(devh))
            if res < 0:
                print("uvc_open error")
                exit(1)

            print("\nDevice opened!")
            print_device_info(devh)
            print_device_formats(devh)

            # Get Y16 format (raw 16-bit thermal data)
            frame_formats = uvc_get_frame_formats_by_guid(devh, VS_FMT_GUID_Y16)
            if len(frame_formats) == 0:
                print("Device does not support Y16 format")
                exit(1)

            # Configure stream
            libuvc.uvc_get_stream_ctrl_format_size(
                devh, byref(ctrl), UVC_FRAME_FORMAT_Y16,
                frame_formats[0].wWidth, frame_formats[0].wHeight,
                int(1e7 / frame_formats[0].dwDefaultFrameInterval)
            )

            # Start streaming
            res = libuvc.uvc_start_streaming(devh, byref(ctrl), PTR_PY_FRAME_CALLBACK, None, 0)
            if res < 0:
                print(f"uvc_start_streaming failed: {res}")
                exit(1)

            print(f"\nStreaming started. Press Ctrl+C to stop.\n")

            frame_count = 0
            start_time = time.time()
            last_capture_time = start_time

            try:
                while True:
                    current_time = time.time()
                    elapsed = current_time - last_capture_time

                    # Check if it's time to capture
                    if elapsed >= time_interval:
                        try:
                            # Get data from queue with timeout
                            data = q.get(True, 0.5)
                            if data is None:
                                break

                            frame_count += 1
                            timestamp = current_time - start_time

                            # Print raw data
                            print_raw_data(data, frame_count, timestamp)

                            # Save to file if requested
                            if args.save:
                                filename = f"{args.save}_frame{frame_count:04d}.npy"
                                np.save(filename, data)
                                print(f"Saved to: {filename}")

                            last_capture_time = current_time

                            # Check if we've reached the frame limit
                            if args.frames and frame_count >= args.frames:
                                print(f"\nCaptured {frame_count} frames. Exiting.")
                                break

                        except:
                            pass
                    else:
                        # Sleep a bit to avoid busy-waiting
                        time.sleep(0.01)

            except KeyboardInterrupt:
                print(f"\n\nInterrupted by user. Captured {frame_count} frames.")

            finally:
                libuvc.uvc_stop_streaming(devh)
                print("Streaming stopped.")

        finally:
            libuvc.uvc_unref_device(dev)

    finally:
        libuvc.uvc_exit(ctx)


if __name__ == '__main__':
    main()
