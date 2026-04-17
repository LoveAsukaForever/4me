#!/usr/bin/env python3
"""
Regenerate ThirdParty/ros_lib message headers using vendored genmsg + rosserial_client
make_library (no ROS install required). Expects these dirs next to the repo root or set env:

  PJ_BATMIN_ROOT  - project root (default: parent of scripts/)

Requires (clone once next to project or adjust paths in _paths()):
  .genmsg_tmp     - https://github.com/ros/genmsg
  .std_msgs_tmp   - https://github.com/ros/std_msgs (noetic-devel branch, msg/)
  .rosserial_upstream - https://github.com/ros-drivers/rosserial (noetic-devel)
"""
from __future__ import annotations

import os
import shutil
import sys
from pathlib import Path


def _paths(root: Path) -> tuple[Path, Path, Path, Path]:
    genmsg = root / ".genmsg_tmp" / "src"
    rc = root / ".rosserial_upstream" / "rosserial_client" / "src"
    std_msgs = root / ".std_msgs_tmp" / "msg"
    rmsgs = root / ".rosserial_upstream" / "rosserial_msgs"
    return genmsg, rc, std_msgs, rmsgs


def main() -> int:
    root = Path(os.environ.get("PJ_BATMIN_ROOT", Path(__file__).resolve().parent.parent))
    out = root / "ThirdParty" / "ros_lib"
    genmsg_src, rc_src, std_msgs_msg, rpkg = _paths(root)

    if not genmsg_src.is_dir():
        print("Missing", genmsg_src, file=sys.stderr)
        return 1
    if not rc_src.is_dir():
        print("Missing", rc_src, file=sys.stderr)
        return 1
    if not std_msgs_msg.is_dir():
        print("Missing", std_msgs_msg, file=sys.stderr)
        return 1
    if not rpkg.is_dir():
        print("Missing", rpkg, file=sys.stderr)
        return 1

    sys.path.insert(0, str(genmsg_src))
    sys.path.insert(0, str(rc_src))

    import types

    _roslib = types.ModuleType("roslib")
    _roslib.message = types.ModuleType("roslib.message")
    _roslib.srvs = types.ModuleType("roslib.srvs")
    sys.modules["roslib"] = _roslib
    sys.modules["roslib.message"] = _roslib.message
    sys.modules["roslib.srvs"] = _roslib.srvs

    from genmsg.gentools import compute_md5
    from genmsg.msg_loader import MsgContext, load_depends, load_msg_by_type, load_srv_from_file

    import rosserial_client.make_library as ml
    from rosserial_client.make_library import Message, PrimitiveDataType, Service

    ROS_TO_EMBEDDED_TYPES = {
        "bool": ("bool", 1, ml.PrimitiveDataType, []),
        "byte": ("int8_t", 1, ml.PrimitiveDataType, []),
        "int8": ("int8_t", 1, ml.PrimitiveDataType, []),
        "char": ("uint8_t", 1, ml.PrimitiveDataType, []),
        "uint8": ("uint8_t", 1, ml.PrimitiveDataType, []),
        "int16": ("int16_t", 2, ml.PrimitiveDataType, []),
        "uint16": ("uint16_t", 2, ml.PrimitiveDataType, []),
        "int32": ("int32_t", 4, ml.PrimitiveDataType, []),
        "uint32": ("uint32_t", 4, ml.PrimitiveDataType, []),
        "int64": ("int64_t", 8, ml.PrimitiveDataType, []),
        "uint64": ("uint64_t", 8, ml.PrimitiveDataType, []),
        "float32": ("float", 4, ml.PrimitiveDataType, []),
        "float64": ("double", 8, ml.PrimitiveDataType, []),
        "time": ("ros::Time", 8, ml.TimeDataType, ["ros/time"]),
        "duration": ("ros::Duration", 8, ml.TimeDataType, ["ros/duration"]),
        "string": ("char*", 0, ml.StringDataType, []),
        "Header": ("std_msgs::Header", 0, ml.MessageDataType, ["std_msgs/Header"]),
    }
    ml.ROS_TO_EMBEDDED_TYPES = ROS_TO_EMBEDDED_TYPES

    msg_search = {
        "std_msgs": [str(std_msgs_msg)],
        "rosserial_msgs": [str(rpkg / "msg")],
    }

    def md5_msg(full_name: str) -> str:
        ctx = MsgContext()
        spec = load_msg_by_type(ctx, full_name, msg_search)
        load_depends(ctx, spec, msg_search)
        return compute_md5(ctx, spec)

    def md5_srv(full_name: str) -> tuple[str, str]:
        ctx = MsgContext()
        path = rpkg / "srv" / (full_name.split("/")[1] + ".srv")
        srv = load_srv_from_file(ctx, str(path), full_name)
        load_depends(ctx, srv, msg_search)
        md5r = compute_md5(ctx, srv.request)
        md5s = compute_md5(ctx, srv.response)
        return md5r, md5s

    # --- copy core rosserial_client ros_lib (ros/, tf/, *.cpp) ---
    src_lib = rc_src / "ros_lib"
    if out.exists():
        shutil.rmtree(out)
    shutil.copytree(src_lib, out)

    # --- messages ---
    gens: list[tuple[str, Path, object]] = []

    for short, full in [
        ("String", "std_msgs/String"),
        ("Time", "std_msgs/Time"),
    ]:
        mpath = std_msgs_msg / f"{short}.msg"
        lines = open(mpath, encoding="utf-8").readlines()
        m = Message(short, "std_msgs", lines, md5_msg(full))
        gens.append((f"std_msgs/{short}.h", out / "std_msgs" / f"{short}.h", m))

    for short, full in [
        ("TopicInfo", "rosserial_msgs/TopicInfo"),
        ("Log", "rosserial_msgs/Log"),
    ]:
        mpath = rpkg / "msg" / f"{short}.msg"
        lines = open(mpath, encoding="utf-8").readlines()
        m = Message(short, "rosserial_msgs", lines, md5_msg(full))
        gens.append((f"rosserial_msgs/{short}.h", out / "rosserial_msgs" / f"{short}.h", m))

    req_md5, res_md5 = md5_srv("rosserial_msgs/RequestParam")
    srv_lines = open(rpkg / "srv" / "RequestParam.srv", encoding="utf-8").readlines()
    srv = Service("RequestParam", "rosserial_msgs", srv_lines, req_md5, res_md5)
    gens.append(("rosserial_msgs/RequestParam.h", out / "rosserial_msgs" / "RequestParam.h", srv))

    for rel, path, obj in gens:
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", encoding="utf-8", newline="\n") as f:
            obj.make_header(f)
        print("Wrote", rel)

    print("Done. ros_lib at", out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
