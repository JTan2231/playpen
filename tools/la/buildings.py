"""Clip LARIAC6 stereo outlines and derive stepped roofs from the 2023 lidar.

Extract the county GDB from https://apps.gis.lacounty.gov/static/hub/lariac_documents/LARIAC6/LARIAC6_Buildings_2020.gdb.zip
then run python tools/la/buildings.py path/to/LARIAC6_Buildings_2020.gdb
after terrain.py and surface.py. Intermediate GeoJSON coordinates are UTM metres.
"""

import sys
from pathlib import Path

import numpy as np
import pyogrio
import pyproj
import rasterio
from rasterio.features import shapes
from scipy.ndimage import binary_opening, median_filter
import shapely
from shapely.geometry import shape

ROOT = Path("build/la")
FOOT = 1200 / 3937  # US survey foot


def outlines(gdb, bounds):
    project = pyproj.Transformer.from_crs(6424, 32611, always_xy=True)
    # The other layer is the change log. Courtyards are also recorded
    # separately from the holes already present in building geometries.
    _, _, wkb, (_, height, roof) = pyogrio.raw.read(
        gdb, layer="LARIAC6_BUILDINGS_2020", columns=["CODE", "HEIGHT", "ELEV"],
        where="CODE = 'Building'", bbox=project.transform_bounds(*bounds, direction="INVERSE"))
    polygons = shapely.transform(shapely.from_wkb(wkb), project.transform, interleaved=False)
    bad = ~shapely.is_valid(polygons)
    polygons[bad] = shapely.make_valid(polygons[bad])
    frame = shapely.box(*bounds)
    edge = ~shapely.covered_by(polygons, frame)
    polygons[edge] = shapely.intersection(polygons[edge], frame)
    parts, indices = shapely.get_parts(shapely.set_precision(polygons, 0.01), return_index=True)
    keep = shapely.area(parts) > 0
    return shapely.orient_polygons(parts[keep]), height[indices[keep]] * FOOT, roof[indices[keep]] * FOOT


def samples(poly, surface, grid):
    x0, y0, x1, y1 = poly.bounds
    col, row = ~grid * (x0, y1)
    right, bottom = ~grid * (x1, y0)
    i, j = int(col), int(row)
    crop = surface[j:int(bottom)+1, i:int(right)+1]
    local = grid * grid.translation(i, j)
    y, x = np.indices(crop.shape)
    mask = shapely.contains_xy(poly, *(local * (x + 0.5, y + 0.5)))
    return crop, mask, local


def new_towers(polygons, roofs, terrain, surface, grid):
    # Some towers (including The Grand LA) rose after the stereo survey.
    # Require a broad, tall lidar return well above trees and bridge decks
    # and little overlap with any existing roof of comparable elevation.
    index = shapely.STRtree(polygons)
    high = binary_opening(surface - terrain > 42, iterations=2)
    for geom, _ in shapes(high.astype("uint8"), mask=high, transform=grid):
        poly = shape(geom)
        if poly.area < 600:
            continue
        poly = poly.buffer(0).simplify(1.5)
        crop, mask, _ = samples(poly, surface, grid)
        typical, peak = np.percentile(crop[mask], [60, 98])
        ids = index.query(poly, predicate="intersects")
        existing = polygons[ids[roofs[ids] >= typical - 10]]
        if shapely.area(shapely.intersection(existing, poly)).sum() < poly.area * .2:
            ground = np.median(samples(poly, terrain, grid)[0][mask])
            yield shapely.orient_polygons(poly), peak - ground, peak


def terraces(poly, crop, mask, local, base, roof):
    # Bound the lidar by the county's measured roof peak. Filter isolated
    # returns and avoid tracing pixel-sized rooftop equipment and edge noise.
    z = np.minimum(median_filter(crop, size=3), roof)
    profile = np.percentile(z[mask], [20, 30, 40, 50, 60, 70, 80, 90, 95, 98])
    low, high = max(profile[0], base + 3), profile[-1]
    if high - low < 6:
        yield poly, roof, 0
        return

    yield poly, low, 0
    # Choose levels from observed surfaces, so sheer towers don't acquire
    # artificial floors between the podium and the top.
    levels = [roof if roof - high < 5 else high]
    for z0 in reversed(profile[1:-1]):
        if levels[-1] - z0 >= 3 and z0 - low >= 3:
            levels.append(z0)
    a = low
    for tier, b in enumerate(reversed(levels), 1):
        active = mask & (z > (a + b) / 2)
        a = b
        for geom, _ in shapes(active.astype("uint8"), mask=active, transform=local):
            region = shape(geom)
            if region.area < 60:
                continue
            # Round off the lidar staircases, then trim back to the stereo outline.
            region = region.buffer(1).simplify(1.5).intersection(poly)
            for part in shapely.get_parts(shapely.set_precision(region, 0.01)):
                if part.area > 50:
                    yield shapely.orient_polygons(part), b, tier


def main(gdb):
    with rasterio.open(ROOT / "terrain.tif") as dem, rasterio.open(ROOT / "surface.tif") as dsm:
        outlines_utm, heights, roofs = outlines(gdb, dem.bounds)
        grid = dem.transform
        x, y = shapely.get_coordinates(shapely.point_on_surface(outlines_utm)).T
        cols, rows = ~grid * (x, y)
        terrain = dem.read(1)
        # Edge fragments can have a representative point on the east/south margin.
        ground = terrain[rows.astype(int).clip(0, dem.height - 1), cols.astype(int).clip(0, dem.width - 1)]
        surface = dsm.read(1)

    # Legacy Glendale outlines have roof elevation only.
    # Some older hilltop footprints reference ground far below the current
    # hillside. Preserve absolute roof elevations and reset implausible bases.
    relative = roofs - ground
    inconsistent = np.isnan(heights) | (abs(relative - heights) > 8)
    heights[inconsistent] = relative[inconsistent]
    # At the Pasadena edge both attributes are absent. Estimate roof level
    # inside the ring. Use a single storey when even lidar is inconclusive.
    missing = ~np.isfinite(heights) | (heights < 1.5) | (relative < 1.5)
    fallback = 0
    for i in np.flatnonzero(missing):
        crop, mask, _ = samples(outlines_utm[i], surface, grid)
        h = np.percentile(crop[mask], 65) - ground[i] if mask.any() else 0
        if h <= 1.5:
            h = 3
            fallback += 1
        heights[i] = h
        roofs[i] = ground[i] + h

    additions = list(new_towers(outlines_utm, roofs, terrain, surface, grid))
    print(len(heights), "outlines,", missing.sum() - fallback, "lidar estimates,",
          fallback, "defaults,", len(additions), "additional towers")
    if additions:
        polys, h, z = zip(*additions)
        outlines_utm = np.append(outlines_utm, polys)
        heights, roofs = np.append(heights, h), np.append(roofs, z)
    large = (heights > 15) & (shapely.area(outlines_utm) > 600)
    count = 0
    with (ROOT / "buildings.geojsonl").open("w") as out:
        for poly, h, z, detailed in zip(outlines_utm, heights, roofs, large):
            base = z - h
            pieces = (terraces(poly, *samples(poly, surface, grid), base, z)
                      if detailed else [(poly, z, 0)])
            for ring, top, tier in pieces:
                out.write(f'{{"type":"Feature","properties":{{"height":{top-base:.2f},'
                          f'"elevation":{top:.2f},"tier":{tier}}},"geometry":{shapely.to_geojson(ring)}}}\n')
                count += tier > 0
    print(count, "extra tiers")


if __name__ == "__main__":
    main(sys.argv[1])
