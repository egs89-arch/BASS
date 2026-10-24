#!/bin/bash
# libcamera capture with hardware H.264, piped into MediaMTX (Bookworm and later).
# When MediaMTX stops this script, stop both halves of the pipe so rpicam-vid
# doesn't keep holding the camera.
trap 'pkill -P $$' INT TERM EXIT
rpicam-vid --timeout 0 --codec h264 --inline --width 640 --height 480 --framerate 15 \
    --nopreview -o - \
  | ffmpeg -hide_banner -loglevel warning -framerate 15 -f h264 -i - -c copy -f rtsp -rtsp_transport tcp rtsp://localhost:8554/cam &
wait $!
