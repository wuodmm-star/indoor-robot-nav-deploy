#!/usr/bin/env python3
"""导航用哪张图（2026-11-01 手机网页「建图 → 换图」用；fw_map.sh 调它）。

导航的默认图写在 fw_mid.launch.py 两行 DeclareLaunchArgument（map_file = 2D yaml，map_3d = 3D pcd），
lidar_localization（localizer:=lidarloc 时才用）另外在 lidarloc_localization.yaml 的 map_path 里写一份。
10-31 换图时就是手改这三处——这里把它变成"只改引号里的路径、每处必须正好 1 处、改前留备份"。
install 里的这两个文件是指向 src 的链接，只改 src。

  fw_map_cfg.py get                      → 打印 {"map_file": …, "map_3d": …, "key": "fw_20261031", "lidarloc_map": …}
  fw_map_cfg.py set <map_file> <map_3d>  → 改三处（备份 *.bak_<时间>_map），打印改了什么
"""
import json
import os
import re
import shutil
import sys
import time

SRC = os.path.expanduser(os.environ.get("FW_SRC", "~/fw_mid_ws2/src"))
LAUNCH = os.path.join(SRC, "fw_mid_nav/launch/fw_mid.launch.py")
LIDARLOC = os.path.join(SRC, "fw_mid_nav/config/lidarloc_localization.yaml")
RE_ARG = r'(DeclareLaunchArgument\("%s",\s*default_value=")([^"]*)(")'
RE_LIDARLOC = r'(?m)^(\s*map_path:\s*")([^"]*)(")'


def _one(pat, s, what):
    m = list(re.finditer(pat, s))
    if len(m) != 1:
        raise SystemExit("%s：应该正好 1 处，找到 %d 处，不改" % (what, len(m)))
    return m[0]


def get():
    s = open(LAUNCH, encoding="utf-8").read()
    mf = _one(RE_ARG % "map_file", s, "fw_mid.launch.py 的 map_file").group(2)
    m3 = _one(RE_ARG % "map_3d", s, "fw_mid.launch.py 的 map_3d").group(2)
    ll = None
    if os.path.exists(LIDARLOC):
        try:
            ll = _one(RE_LIDARLOC, open(LIDARLOC, encoding="utf-8").read(), "lidarloc map_path").group(2)
        except SystemExit:
            ll = None
    return {"map_file": mf, "map_3d": m3, "key": os.path.splitext(os.path.basename(mf))[0], "lidarloc_map": ll}


def set_(map_file, map_3d):
    for p in (map_file, map_3d):
        if not os.path.isfile(p):
            raise SystemExit("文件不在：%s" % p)
    tag = time.strftime("%Y%m%d_%H%M%S")
    changed = []
    s = open(LAUNCH, encoding="utf-8").read()
    for name, val in (("map_file", map_file), ("map_3d", map_3d)):
        m = _one(RE_ARG % name, s, "fw_mid.launch.py 的 " + name)
        if m.group(2) != val:
            s = s[:m.start(2)] + val + s[m.end(2):]
            changed.append("%s：%s → %s" % (name, m.group(2), val))
    if changed:
        shutil.copy2(LAUNCH, LAUNCH + ".bak_%s_map" % tag)
        tmp = LAUNCH + ".tmp_map"
        open(tmp, "w", encoding="utf-8").write(s)
        os.replace(tmp, LAUNCH)
    if os.path.exists(LIDARLOC):
        y = open(LIDARLOC, encoding="utf-8").read()
        m = _one(RE_LIDARLOC, y, "lidarloc map_path")
        if m.group(2) != map_3d:
            shutil.copy2(LIDARLOC, LIDARLOC + ".bak_%s_map" % tag)
            tmp = LIDARLOC + ".tmp_map"
            open(tmp, "w", encoding="utf-8").write(y[:m.start(2)] + map_3d + y[m.end(2):])
            os.replace(tmp, LIDARLOC)
            changed.append("lidarloc map_path：%s → %s" % (m.group(2), map_3d))
    now = get()
    if now["map_file"] != map_file or now["map_3d"] != map_3d:
        raise SystemExit("改完核对不对：%s" % json.dumps(now, ensure_ascii=False))
    return {"changed": changed, "backup_tag": tag if changed else None, "now": now}


if __name__ == "__main__":
    if len(sys.argv) >= 2 and sys.argv[1] == "get":
        print(json.dumps(get(), ensure_ascii=False))
    elif len(sys.argv) == 4 and sys.argv[1] == "set":
        print(json.dumps(set_(sys.argv[2], sys.argv[3]), ensure_ascii=False))
    else:
        print(__doc__)
        sys.exit(2)
