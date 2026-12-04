#!/bin/bash
# Starts a virtual desktop reachable from any web browser at http://localhost:6080
RES=${VNC_RESOLUTION:-1600x900}
export DISPLAY=:1

rm -f /tmp/.X1-lock /tmp/.X11-unix/X1
Xvnc :1 -geometry "$RES" -depth 24 -SecurityTypes None -localhost -rfbport 5901 -AlwaysShared &
sleep 2

# No GPU inside the VNC desktop -> software OpenGL (works everywhere, a bit slower)
export LIBGL_ALWAYS_SOFTWARE=1
dbus-launch --exit-with-session startxfce4 >/tmp/xfce.log 2>&1 &

echo ""
echo "=============================================="
echo "  Desktop ready: open http://localhost:6080"
echo "=============================================="
exec websockify --web=/usr/share/novnc 6080 localhost:5901
