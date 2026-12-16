"""Validate visual_survey output and embed actual camera PNGs in one offline HTML file."""
import argparse
import base64
import hashlib
import json
from pathlib import Path

from PIL import Image


CELLS = {
    "earbuds": ("AirPods Pro 归盒", "观察窗光在白色外壳上的移动、硅胶耳塞的漫反射和底座接触阴影。"),
    "zipper": ("拉链闭合", "布带纤维跟随布面移动，铜齿与织物对侧窗光的反应不同。"),
    "lens": ("镜头安装", "观察镜身的阳极氧化表面和卡口金属的高光宽度。"),
    "binder": ("装入活页", "观察金属扣环、纸张和皮面在同一束光下的差异。"),
    "stapler": ("补装订书钉", "观察烤漆上盖与金属钉槽的反射，以及工具在切割垫上的投影。"),
    "lint-filter": ("滤网装回", "观察白色注塑件的轮廓高光与滤网边缘。"),
    "01": ("RJ45 网线插接", "查看蓝色护套、夹指和防静电接地点。"),
    "15": ("轴承与挡圈", "观察磨削金属的方向性高光、轴肩边缘和后板量规。"),
    "02": ("USB-C 供电", "留意焊盘与防静电垫的表面差异。"),
    "03": ("USB-A 数据采集", "对照采集仪外壳、面板旋钮与线缆表面的反射。"),
    "04": ("M3 螺钉与扳手", "查看工装台的孔口、内六角扳手和夹指投影。"),
    "09": ("ICSP 排针", "检查排针、阻焊层和料架的边缘。"),
    "10": ("排线翻盖锁", "观察柔性排线与夹具的高光变化。"),
    "11": ("M.2 存储模组", "观察板卡、插槽外壳和固定件。"),
    "12": ("DIN 导轨继电器", "对照导轨镀层和继电器外壳的明暗关系。"),
    "13": ("端子排接线", "查看接线端子侧壁阴影和线皮反射。"),
    "18": ("活塞密封圈", "观察橡胶、导锥和金属轴面的反射差异。"),
    "21": ("镜片与压圈", "检查镜面高光和光学平台的暗部细节。"),
    "23": ("线束布线", "观察线束、卡扣和面板之间的接触阴影。"),
    "26": ("玻片与载物台", "观察玻片边缘与暗色载台的对比。"),
    "30": ("双销检具", "检查定位销、滑动面和夹具的加工纹理。"),
}
CAMERAS = {"head": "头部相机", "left_wrist": "左腕相机", "right_wrist": "右腕相机"}
STAGES = ("legacy", "light", "material", "realistic")


def encode(path, width=None, checksum=None):
    blob = path.read_bytes()
    if checksum and hashlib.sha256(blob).hexdigest() != checksum:
        raise ValueError(f"Camera checksum mismatch: {path}")
    mime = "video/mp4" if width is None else "image/png"
    if width is not None:
        with Image.open(path) as image:
            if image.size != (width, width*3//4) or image.format != "PNG":
                raise ValueError(path)
            image.verify()
    return f"data:{mime};base64," + base64.b64encode(blob).decode("ascii")


def station(root, key, extras):
    folder = root/key
    records = {}
    for profile in STAGES:
        path = folder/profile/"metadata.json"
        if path.is_file():
            row = json.loads(path.read_bytes())
            if row["profile"] != profile:
                raise ValueError(f"Wrong profile at {path}")
            records[profile] = row
    ref = records["legacy"]
    expected_key = f"base/{key}-ac-n00" if key.isdecimal() else "life/"+key
    if "realistic" not in records or ref["key"] != expected_key:
        raise ValueError(f"Missing comparison or wrong workcell at {folder}")
    for row in records.values():
        if (any(row[k] != ref[k] for k in ("key", "seed", "state_sha256", "width", "samples"))
                or row["cameras"].keys() != ref["cameras"].keys()):
            raise ValueError(f"Different case, state, budget or camera set at {folder}")
    views = []
    for frame in extras.get("views", []):
        item = dict(label=frame["label"], width=frame["width"], samples=frame["samples"])
        for stage in STAGES:
            item[stage] = encode(root/frame["path"].format(stage=stage), item["width"])
        views.append(item)
    for camera in ref["cameras"]:
        item = dict(label=CAMERAS[camera], width=ref["width"], samples=ref["samples"])
        for profile, row in records.items():
            item[profile] = encode(folder/profile/(camera+".png"), item["width"], row["cameras"][camera])
        views.append(item)
    title, note = CELLS[key]
    cell = dict(id=key, title=title, group="工业" if key.isdecimal() else "生活",
                note=note + extras.get("note", ""), views=views)
    if "video" in extras:
        cell["video"] = encode(root/extras["video"])
    return cell


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("survey", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--extras", type=Path, help="Optional local JSON of additional matched views and movies")
    args = parser.parse_args()
    extras = json.loads(args.extras.read_bytes()) if args.extras else {}
    rows = [station(args.survey, key, extras.get(key, {})) for key in CELLS if (args.survey/key).is_dir()]
    if not rows:
        parser.error("No camera sets found")
    template = Path(__file__).with_name("visual_review.html").read_text(encoding="utf-8")
    data = json.dumps(rows, ensure_ascii=False, separators=(",", ":")).replace("<", "\\u003c")
    with args.output.open("x", encoding="utf-8", newline="\n") as f:
        f.write(template.replace("__VISUAL_DATA__", data))
    print(f"{len(rows)} scenes, {sum(len(row['views']) for row in rows)} matched views")


if __name__ == "__main__":
    main()
