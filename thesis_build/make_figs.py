# -*- coding: utf-8 -*-
"""生成论文插图：裁剪 RViz 截图、拼接多子图并加 (a)(b)(c) 标签。"""
import os
from PIL import Image, ImageDraw, ImageFont

FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
OUT = "thesis_build/figs_new"
os.makedirs(OUT, exist_ok=True)


def label(im, text):
    im = im.convert("RGB")
    d = ImageDraw.Draw(im)
    f = ImageFont.truetype(FONT, max(18, int(im.height * 0.05)))
    pad = 6
    tw, th = d.textbbox((0, 0), text, font=f)[2:]
    d.rectangle([0, 0, tw + 2 * pad, th + 2 * pad], fill=(255, 255, 255))
    d.text((pad, pad), text, font=f, fill=(0, 0, 0))
    return im


def fit_h(im, h):
    w = int(im.width * h / im.height)
    return im.resize((w, h), Image.LANCZOS)


def fit_w(im, w):
    h = int(im.height * w / im.width)
    return im.resize((w, h), Image.LANCZOS)


def scene():
    a = fit_h(Image.open("pictures/本项目用到的gazebo仿真地图全景.png"), 430)
    b = fit_h(Image.open("pictures/无人机在gazebo仿真地图中（内部视角）（初始化状态）.png"), 430)
    a, b = label(a, "(a)"), label(b, "(b)")
    gap = 16
    canvas = Image.new("RGB", (a.width + gap + b.width, 430), "white")
    canvas.paste(a, (0, 0))
    canvas.paste(b, (a.width + gap, 0))
    canvas.save(f"{OUT}/fig_scene.png")
    print("fig_scene", canvas.size)


def full_map():
    src = ("pictures/NBVPlanner探索完后的完整点云地图"
           "（和NBVPlanner陷入局部后没有探索到的地方.png图互补）.png")
    im = Image.open(src).crop((358, 86, 1158, 632))
    im.save(f"{OUT}/fig_full_map.png")
    print("fig_full_map", im.size)


def partial_map():
    im = Image.open("pictures/无人机使用NBVPlanner执行探索中的点云地图.png")
    im.save(f"{OUT}/fig_partial_map.png")
    print("fig_partial_map", im.size)


def local_min():
    loop = Image.open("pictures/NBVPlanner陷入局部后的轨迹，可以看出一直在原地打转.png").crop((390, 100, 1146, 624))
    zoom = Image.open("pictures/原地打转图放大后的细节.png")
    miss = Image.open("pictures/NBVPlanner陷入局部后没有探索到的地方.png")
    loop = label(loop, "(a)")
    rw = 360
    zoom = label(fit_w(zoom, rw), "(b)")
    miss = label(fit_w(miss, rw), "(c)")
    gap = 18
    H = max(loop.height, zoom.height + gap + miss.height)
    canvas = Image.new("RGB", (loop.width + gap + rw, H), "white")
    canvas.paste(loop, (0, 0))
    canvas.paste(zoom, (loop.width + gap, 0))
    canvas.paste(miss, (loop.width + gap, zoom.height + gap))
    canvas.save(f"{OUT}/fig_local_min.png")
    print("fig_local_min", canvas.size)


if __name__ == "__main__":
    scene()
    partial_map()
    full_map()
    local_min()
