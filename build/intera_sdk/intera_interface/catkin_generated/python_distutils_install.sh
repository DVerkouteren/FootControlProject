#!/bin/sh

if [ -n "$DESTDIR" ] ; then
    case $DESTDIR in
        /*) # ok
            ;;
        *)
            /bin/echo "DESTDIR argument must be absolute... "
            /bin/echo "otherwise python's distutils will bork things."
            exit 1
    esac
fi

echo_and_run() { echo "+ $@" ; "$@" ; }

echo_and_run cd "/home/team18/Desktop/FootControlProject/src/intera_sdk/intera_interface"

# ensure that Python install destination exists
echo_and_run mkdir -p "$DESTDIR/home/team18/Desktop/FootControlProject/install/lib/python2.7/dist-packages"

# Note that PYTHONPATH is pulled from the environment to support installing
# into one location when some dependencies were installed in another
# location, #123.
echo_and_run /usr/bin/env \
    PYTHONPATH="/home/team18/Desktop/FootControlProject/install/lib/python2.7/dist-packages:/home/team18/Desktop/FootControlProject/build/lib/python2.7/dist-packages:$PYTHONPATH" \
    CATKIN_BINARY_DIR="/home/team18/Desktop/FootControlProject/build" \
    "/usr/bin/python2" \
    "/home/team18/Desktop/FootControlProject/src/intera_sdk/intera_interface/setup.py" \
     \
    build --build-base "/home/team18/Desktop/FootControlProject/build/intera_sdk/intera_interface" \
    install \
    --root="${DESTDIR-/}" \
    --install-layout=deb --prefix="/home/team18/Desktop/FootControlProject/install" --install-scripts="/home/team18/Desktop/FootControlProject/install/bin"
