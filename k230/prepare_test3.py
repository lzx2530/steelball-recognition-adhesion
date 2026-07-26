import argparse
import io
import json
import shutil
import time
from pathlib import Path
from urllib.request import Request, urlopen

from PIL import Image


OUTPUT_SIZE = 320
MIN_VISIBLE_RATIO = 0.5


def parse_arguments():
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    return parser.parse_args()


def read_records(path):
    with path.open("r", encoding="utf-8") as source:
        return [json.loads(line) for line in source if line.strip()]


def download_image(url):
    request = Request(url, headers={"User-Agent": "Mozilla/5.0"})
    with urlopen(request, timeout=30) as response:
        return Image.open(io.BytesIO(response.read())).convert("RGB")


def crop_positions(width, height):
    side = min(width, height)
    if width > height:
        return [(0, 0, side), (width - side, 0, side)]
    if height > width:
        return [(0, 0, side), (0, height - side, side)]
    return [(0, 0, side)]


def map_boxes(boxes, image_width, image_height, crop_x, crop_y, crop_side):
    mapped = []
    has_partial_box = False
    for box in boxes:
        _, center_x, center_y, width, height = box
        left = (center_x - width / 2) * image_width
        top = (center_y - height / 2) * image_height
        right = (center_x + width / 2) * image_width
        bottom = (center_y + height / 2) * image_height
        intersection_left = max(left, crop_x)
        intersection_top = max(top, crop_y)
        intersection_right = min(right, crop_x + crop_side)
        intersection_bottom = min(bottom, crop_y + crop_side)
        intersection_width = max(0.0, intersection_right - intersection_left)
        intersection_height = max(0.0, intersection_bottom - intersection_top)
        intersection_area = intersection_width * intersection_height
        box_area = (right - left) * (bottom - top)
        if intersection_area == 0.0:
            continue
        if intersection_area / box_area < MIN_VISIBLE_RATIO:
            has_partial_box = True
            continue
        mapped_center_x = (
            (intersection_left + intersection_right) / 2 - crop_x
        ) / crop_side
        mapped_center_y = (
            (intersection_top + intersection_bottom) / 2 - crop_y
        ) / crop_side
        mapped_width = min(1.0, intersection_width / crop_side)
        mapped_height = min(1.0, intersection_height / crop_side)
        mapped_center_x = min(
            1.0 - mapped_width / 2,
            max(mapped_width / 2, mapped_center_x),
        )
        mapped_center_y = min(
            1.0 - mapped_height / 2,
            max(mapped_height / 2, mapped_center_y),
        )
        mapped.append((mapped_center_x, mapped_center_y, mapped_width, mapped_height))
    return mapped, has_partial_box


def write_label(path, boxes):
    with path.open("w", encoding="utf-8") as destination:
        for center_x, center_y, width, height in boxes:
            destination.write(
                "0 %.8f %.8f %.8f %.8f\n"
                % (center_x, center_y, width, height)
            )


def prepare_output(output):
    if output.exists():
        raise RuntimeError("output directory already exists: %s" % output)
    for split in ("train", "val"):
        (output / "images" / split).mkdir(parents=True)
        (output / "labels" / split).mkdir(parents=True)


def create_dataset(input_path, output):
    records = read_records(input_path)
    images = [record for record in records if record.get("type") == "image"]
    prepare_output(output)
    statistics = {
        "source_images": len(images),
        "written_images": 0,
        "written_boxes": 0,
        "skipped_partial_tiles": 0,
        "download_failures": [],
        "splits": {"train": {"images": 0, "boxes": 0}, "val": {"images": 0, "boxes": 0}},
    }
    try:
        for index, record in enumerate(images, start=1):
            split = record.get("split")
            if split not in statistics["splits"]:
                raise RuntimeError("invalid split for %s: %s" % (record["file"], split))
            try:
                image = download_image(record["url"])
            except Exception as error:
                statistics["download_failures"].append(
                    {"file": record["file"], "error": str(error)}
                )
                print("[SKIP] download failed:", record["file"], error)
                continue
            width, height = image.size
            boxes = record.get("annotations", {}).get("boxes", [])
            for tile_index, (crop_x, crop_y, crop_side) in enumerate(
                crop_positions(width, height)
            ):
                mapped_boxes, has_partial_box = map_boxes(
                    boxes, width, height, crop_x, crop_y, crop_side
                )
                if has_partial_box:
                    statistics["skipped_partial_tiles"] += 1
                    continue
                tile = image.crop(
                    (crop_x, crop_y, crop_x + crop_side, crop_y + crop_side)
                ).resize((OUTPUT_SIZE, OUTPUT_SIZE), Image.Resampling.LANCZOS)
                stem = "%05d_%d" % (index, tile_index)
                image_path = output / "images" / split / (stem + ".jpg")
                label_path = output / "labels" / split / (stem + ".txt")
                tile.save(image_path, quality=95)
                write_label(label_path, mapped_boxes)
                statistics["written_images"] += 1
                statistics["written_boxes"] += len(mapped_boxes)
                statistics["splits"][split]["images"] += 1
                statistics["splits"][split]["boxes"] += len(mapped_boxes)
            print("[OK] %d/%d %s" % (index, len(images), record["file"]))
            time.sleep(0.05)
        (output / "data.yaml").write_text(
            "path: .\ntrain: images/train\nval: images/val\nnames:\n  0: ball\n",
            encoding="utf-8",
        )
        (output / "statistics.json").write_text(
            json.dumps(statistics, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
    except Exception:
        shutil.rmtree(output)
        raise


def main():
    arguments = parse_arguments()
    create_dataset(arguments.input, arguments.output)


if __name__ == "__main__":
    main()
