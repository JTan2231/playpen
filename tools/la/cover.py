"""Sample LA County tree cover and USDA four-band orthophotos on the 2 m grid."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import rasterio
import requests
from rasterio.io import MemoryFile
from requests.adapters import HTTPAdapter
from urllib3.util.retry import Retry

SERVICES = {
    "canopy": "https://image.gis.lacounty.gov/image/rest/services/LARIAC7/TREE_CANOPY_2023",
    "naip": "https://imagery.geoplatform.gov/iipp/rest/services/NAIP/NAIP_plus",
}
DATA = Path("build/la")


def fetch(job):
    layer, x, y = job
    path = DATA / layer / f"{x}_{y}.tif"
    if not path.exists():
        params = dict(bbox=f"{x},{y},{x+4000},{y+3000}", bboxSR=32611, imageSR=32611,
                      size="2000,1500", format="tiff", f="image")
        if layer == "canopy":
            params.update(interpolation="RSP_NearestNeighbor", compression="LZ77")
        else:
            params.update(bandIds="0,1,2,3")
        with requests.Session() as session:
            retry = Retry(total=4, backoff_factor=2, status_forcelist=[500, 502, 503, 504])
            session.mount("https://", HTTPAdapter(max_retries=retry))
            url = SERVICES[layer] + "/ImageServer/exportImage"
            response = session.get(url, params=params, timeout=120)
            response.raise_for_status()
            with MemoryFile(response.content) as data, data.open() as src:
                tile = src.read()
            path.write_bytes(response.content)
            return tile
    with rasterio.open(path) as src:
        return src.read()


if __name__ == "__main__":
    for name in SERVICES:
        (DATA / name).mkdir(parents=True, exist_ok=True)
        jobs = [(name, x, y) for y in range(3782000, 3766999, -3000)
                for x in range(377000, 393000, 4000)]
        with ThreadPoolExecutor(3) as workers:
            tiles = list(workers.map(fetch, jobs))
        mosaic = np.block([tiles[i:i+4] for i in range(0, len(tiles), 4)])
        np.save(DATA / name, mosaic.squeeze())
