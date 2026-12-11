# Makes webots_ros2 treat WSL2 as plain Linux so it uses the Linux Webots.
import platform
_orig = platform.uname
def _uname():
    r = _orig()
    return r._replace(release=r.release.replace("microsoft-standard", "linux-standard"))
platform.uname = _uname
