"""One controller per ROS domain on this Linux host."""
import fcntl
import os


def controller_lock():
    handle=open(f'/tmp/robomini-vision-controller-{os.environ.get("ROS_DOMAIN_ID","0")}.lock','a')
    try:fcntl.flock(handle,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:
        handle.close()
        raise RuntimeError('Another vision controller is running in this ROS domain. Stop it first.')
    return handle
