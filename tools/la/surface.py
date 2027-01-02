"""Sample NASA WERK Los Angeles 2023 lidar DSM on the same grid as terrain.py.

Source: https://wifire-data.sdsc.edu/dataset/nasa-werk-dem-ca-losangeles-1-b23 (CC0)
"""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from time import sleep

import numpy as np
import rasterio
import requests
from rasterio.io import MemoryFile
from rasterio.transform import from_origin
from rasterio.warp import Resampling, reproject
from rasterio.windows import Window

BASE = "https://scil-data.sdsc.edu/data/nasa-werk/CA_LosAngeles_1_B23"
OUT = Path("build/la/surface.tif")
CACHE = OUT.parent / "dem" / "surface"


def tile(xy):
    x, y = xy
    window = Window((x - 377) * 500, (3784 - y) * 500, 500, 500)
    path = CACHE / f"{x}-{y}.npy"
    if path.exists():
        return window, np.load(path)

    # NASA WERK uses lower-left 1 km grid points. Band 2 is elevation
    # above the vertical datum including buildings, bridges and vegetation.
    name = f"USGS_LPC_CA_LosAngeles_B23_11SLT0{x}00{y}00_topographic_cog_1m.tif"
    data = np.empty((500, 500), dtype="float32")
    for attempt in range(4):
        try:
            response = requests.get(f"{BASE}/{name}", timeout=60)
            response.raise_for_status()
            with MemoryFile(response.content) as buf, buf.open() as src:
                reproject(rasterio.band(src, 2), data, dst_crs="EPSG:32611",
                          dst_transform=from_origin(x * 1000, (y + 1) * 1000, 2, 2),
                          resampling=Resampling.average, dst_nodata=np.nan)
            np.save(path, data)
            return window, data
        except (requests.RequestException, rasterio.errors.RasterioError):
            if attempt == 3:
                raise
            sleep(2 ** attempt)


def main():
    CACHE.mkdir(parents=True, exist_ok=True)
    tiles = [(x, y) for y in range(3784, 3766, -1) for x in range(377, 393)]
    with rasterio.open(OUT.with_name("terrain.tif")) as ground, \
         rasterio.open(OUT, "w", **ground.profile, predictor=3) as dest, \
         ThreadPoolExecutor(4) as pool:
        for i, (window, data) in enumerate(pool.map(tile, tiles), start=1):
            # Missing returns (e.g. open water) fall back to the bare earth.
            dest.write(np.fmax(ground.read(1, window=window), data), 1, window=window)
            if i % 16 == 0:
                print(f"DSM tiles {i}/{len(tiles)}", flush=True)


if __name__ == "__main__":
    main()
