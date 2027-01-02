"""Crop USGS 3DEP 1 m bare-earth lidar DEMs to the map. Heights in NAVD88 metres.

Source: https://data.usgs.gov/datacatalog/data/USGS%3A77ae0551-c61e-4979-aedd-d797abdcde0e
"""

from pathlib import Path

import rasterio
from rasterio.enums import Resampling
from rasterio.transform import from_origin
from rasterio.vrt import WarpedVRT
from rasterio.windows import Window

PROJECT = "CA_LosAngeles_B23"
BASE = "https://prd-tnm.s3.amazonaws.com/StagedProducts/Elevation/1m/Projects"
OUT = Path("build/la/terrain.tif")


def main():
    OUT.parent.mkdir(parents=True, exist_ok=True)
    with rasterio.Env(GDAL_DISABLE_READDIR_ON_OPEN="EMPTY_DIR", GDAL_HTTP_MAX_RETRY="4"), \
         rasterio.open(OUT, "w", driver="GTiff", count=1, dtype="float32", width=8000,
                       height=9000, crs="EPSG:32611", tiled=True, compress="deflate",
                       predictor=3, transform=from_origin(377000, 3785000, 2, 2)) as dest:
        # File names identify the upper-left 10 km grid point. Each file
        # includes a small overlap, so sample on the destination grid.
        for y in (379, 378, 377):
            for x in (37, 38, 39):
                tile = f"USGS_1M_11_x{x}y{y}_{PROJECT}.tif"
                area = Window((x * 10000 - 377000) // 2, (3785000 - y * 10000) // 2,
                              5000, 5000).crop(dest.height, dest.width)
                with rasterio.open(f"{BASE}/{PROJECT}/TIFF/{tile}") as src, \
                     WarpedVRT(src, crs=dest.crs, transform=dest.window_transform(area),
                               width=area.width, height=area.height,
                               resampling=Resampling.average) as dem:
                    heights = dem.read(1, masked=True)
                    if heights.count() != heights.size:
                        raise ValueError(f"Missing elevation data in {tile}")
                    print(tile, heights.min(), heights.max(), flush=True)
                    dest.write(heights, 1, window=area)


if __name__ == "__main__":
    main()
