"""Pack the Glendale to Chinatown scene. Run from the repository root."""
import gzip
import json
import re
import shutil
import struct
import unicodedata
from pathlib import Path

import mapbox_earcut
import numpy as np
import rasterio
from rasterio.features import rasterize
from rasterio.transform import from_origin
from scipy import ndimage
from shapely.geometry import shape

DATA = Path("build/la")
WEST, SOUTH = 377000, 3767000
NORTH = SOUTH + 18000
ORIGIN = np.array([WEST, SOUTH])
GRID = from_origin(WEST, NORTH, 2, 2)


def fields(out, fmt, *args):
    out.write(struct.pack("<" + fmt, *args))


def raster(name):
    with rasterio.open(DATA / name) as src:
        return src.read(1)


def buildings():
    """Keep ring boundaries for walls and triangulate roofs, including holes."""
    count = 0
    # Classify roofs into a small set of map colours. Sample the interior
    # near the centroid and smooth over vents and other small equipment.
    red, green, blue = [ndimage.uniform_filter(band, 3) for band in
                        np.load(DATA / "naip.npy", mmap_mode="r")[:3]]
    with (DATA / "buildings.bin").open("wb") as out:
        fields(out, "I", 0)
        for line in (DATA / "buildings.geojsonl").open():
            item = json.loads(line)
            tags = item["properties"]
            rings = item["geometry"]["coordinates"]
            ends = np.cumsum([len(r) - 1 for r in rings], dtype=np.uint32)
            xy = np.concatenate([r[:-1] for r in rings])
            points = np.rint((xy[:, :2] - ORIGIN) * 100).astype("<i4")
            x, y = points.mean(axis=0) / 100
            # Replace the lidar stair steps on the planetarium with the
            # measured dome. Retain the footprint, drum and entry pavilion.
            if tags["tier"] >= 2 and abs(x-3077) < 13 and abs(y-9015) < 13:
                continue
            i, j = min(8999, int((18000-y)/2)), min(7999, int(x/2))
            r, g, b = int(red[i, j]), int(green[i, j]), int(blue[i, j])
            color = 4 if r-g > 14 and r-b > 20 else min(3, max(0, (g-65)//40))
            tri = mapbox_earcut.triangulate_int32(points, ends)
            if not tri.size:
                continue
            fields(out, "BHHHHH", color, round(tags["elevation"] * 10), round(tags["height"] * 10),
                   len(ends), len(points), len(tri) // 3)
            out.write(ends.astype("<u2").tobytes())
            out.write(points.tobytes())
            out.write(tri.astype("<u2").tobytes())
            count += 1
        out.seek(0)
        fields(out, "I", count)
        print(count, "building solids", flush=True)


# Land classes, in increasing paint priority. See the palette in la_map.cpp.
def land_class(t):
    use, leisure, nature = t.get("landuse"), t.get("leisure"), t.get("natural")
    if t.get("water") in ("river", "stream"):
        return 18
    if nature == "water" or t.get("waterway") == "riverbank" or leisure == "swimming_pool":
        return 10
    if leisure == "pitch":
        return 9
    if t.get("amenity") == "parking" or t.get("area:highway"):
        return 8
    if nature in ("sand", "bare_rock", "scree") or use in ("construction", "quarry"):
        return 7
    if use in ("forest", "orchard") or nature == "wood":
        return 6
    if nature in ("scrub", "heath", "grassland") or use == "meadow":
        return 5
    if use in ("grass", "village_green", "cemetery", "recreation_ground") or leisure in (
            "golf_course", "park", "garden", "nature_reserve", "playground"):
        return 4
    if use == "railway":
        return 3
    if use == "industrial":
        return 2
    if use in ("retail", "commercial") or t.get("amenity") in ("school", "hospital", "university"):
        return 1


def ground(out, terrain, surface, areas):
    # The 4 m mesh vertices fall halfway between 2 m lidar cells.
    grid = np.pad(terrain, 1, mode="edge")
    grid = grid.reshape(4501, 2, 4001, 2).mean(axis=(1, 3))
    z = np.rint(grid[::-1] * 10).astype("<i2")
    out.write(np.diff(z, axis=1, prepend=np.int16(0)).tobytes())

    cover = rasterize(sorted(areas, key=lambda a: a[1]), out_shape=terrain.shape,
                      transform=GRID, dtype="uint8")
    canopy = np.load(DATA / "canopy.npy").astype(bool)
    red, green, _, nir = np.load(DATA / "naip.npy", mmap_mode="r")
    # OSM describes the whole flood channel here. A relatively low NIR
    # return separates open water from the vegetated bars and concrete.
    channel = cover == 18
    cover[channel & (nir < .96 * green) & (green < 140)] = 10
    cover[channel & (nir > 1.24 * red)] = 4
    cover[(cover <= 2) & ~canopy & (nir > 1.72 * red)] = 4
    # Shadows cast southeast. Advance the highest ray by one column and row
    # per step, losing 3 m of height per 2.83 m of horizontal travel.
    shade = surface[0]
    for y in range(1, len(cover)):
        shade = np.maximum(surface[y], np.roll(shade, 1) - 3)
        shade[0] = surface[y, 0]
        cover[y, shade > surface[y] + .6] |= 32
    cover[canopy] |= 64
    out.write(cover[::-1].tobytes())

    # Find distinct high points inside the county canopy mask. Foliage
    # dimensions are estimates; the locations and heights come from lidar.
    h = np.where(canopy, surface - terrain, 0)
    peaks = ndimage.maximum_filter(h, size=5)
    y, x = np.where((h == peaks) & (h >= 3) & (h < 45))
    trees = np.column_stack((x * 2 + 1, 17999 - y * 2, np.rint(h[y, x] * 10)))
    fields(out, "I", len(trees))
    out.write(trees.astype("<u2").tobytes())
    print(len(trees), "canopy peaks", flush=True)


def number(value):
    feet = re.fullmatch(r"(\d+)'(\d+)\"", value or "")
    if feet:
        return int(feet[1]) * .3048 + int(feet[2]) * .0254
    match = re.match(r"^([0-9]+(?:\.[0-9]+)?)\s*(m|ft|')?$", value or "")
    if match:
        return float(match[1]) * (.3048 if match[2] in ("ft", "'") else 1)


def way_class(t):
    if t.get("tunnel", "no") != "no" or t.get("location") == "underground":
        return None
    road = t.get("highway")
    if t.get("waterway") in ("river", "canal", "stream", "drain"):
        return 11, 4 if t.get("waterway") == "river" else 2
    if t.get("railway") in ("rail", "light_rail", "tram", "funicular", "narrow_gauge"):
        return 17, 3
    if road in ("path", "footway", "bridleway", "cycleway", "steps", "track"):
        return 12, 2
    if road in ("service", "pedestrian", "living_street"):
        return 13, 4 if t.get("service") in ("driveway", "parking_aisle") else 5
    if not road:
        return None
    lanes = number(t.get("lanes"))
    if road in ("motorway", "motorway_link", "trunk"):
        ramp = road.endswith("_link")
        return 16, (lanes or (1 if ramp else 4)) * 3.66 + (2.5 if ramp else 5.5)
    if road in ("residential", "unclassified", "tertiary", "secondary", "primary") or road.endswith("_link"):
        one = t.get("oneway") in ("yes", "1", "-1")
        main = road in ("primary", "secondary", "tertiary")
        # LA Bureau of Street Services pavement medians for this area.
        width = {"primary": 21.3, "secondary": 17.1, "tertiary": 14,
                 "unclassified": 12.2}.get(road, 9.1)
        if one or road.endswith("_link"):
            width = 3.3 * lanes + 2.5 if lanes else width * .6
        elif lanes and main:
            width = {2: 12.8, 3: 15.2, 4: 18.3 if road == "primary" else 17.1,
                     5: 18.9, 6: 21.3}.get(lanes, width)
        return (15 if main else 14), width


def deck(line, terrain, surface):
    # A bridge deck is absent from the bare-earth DEM. Follow the lidar
    # surface along its axis, suppressing cars, trees and higher crossings.
    xy = np.array(line.segmentize(5).coords)
    x = np.clip(((xy[:, 0] - WEST) / 2).astype(int), 0, 7999)
    y = np.clip(((NORTH - xy[:, 1]) / 2).astype(int), 0, 8999)
    z = ndimage.median_filter(surface[y, x], size=7, mode="nearest")
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    # Limit spurious spikes to a plausible grade from each approach.
    for a in (1, -1):
        profile, dist = z[::a], s[::a]
        profile[:] = np.minimum.accumulate(profile - a * .11 * dist) + a * .11 * dist
    return xy, np.maximum(ndimage.gaussian_filter1d(z, 1), terrain[y, x] + .2)


def streets(out, ways, terrain, surface):
    print(len(ways), "ways", flush=True)
    fields(out, "I", len(ways))
    for kind, width, bridge, geom in sorted(ways, key=lambda w: w[0]):
        if bridge:
            xy, z = deck(geom, terrain, surface)
        else:
            xy = np.asarray(geom.coords)
        fields(out, "BBHH", kind, bridge, round(width * 100), len(xy))
        coords = np.rint((xy - ORIGIN) * 100).astype("<i4")
        if bridge:
            record = np.empty(len(xy), dtype=[("xy", "<i4", 2), ("z", "<u2")])
            record["xy"], record["z"] = coords, np.rint(z * 10)
            out.write(record.tobytes())
        else:
            out.write(coords.tobytes())


# Label anchors in UTM metres, from OSM sites and neighbourhood points.
SITES = [
    (0, 384309, 3779220, "Glendale"), (0, 385664, 3769780, "Chinatown"),
    (1, 380119, 3778190, "Griffith Park"), (1, 385554, 3770982, "Dodger Stadium"),
    (1, 384251, 3783635, "Verdugo Mountains"), (1, 385918, 3769055, "Union Station"),
    (1, 384433, 3768185, "Downtown LA"), (1, 380078, 3776031, "Griffith Observatory"),
    (1, 385935, 3772097, "Elysian Park"), (1, 383383, 3773757, "Silver Lake Reservoir"),
    (2, 386394, 3770444, "LA State Historic Park"), (2, 381233, 3779322, "LA Zoo"),
    (2, 383883, 3776573, "Glendale Station"), (2, 392359, 3780658, "Rose Bowl"),
    (2, 384923, 3779119, "Glendale City Hall"), (2, 385302, 3768806, "LA City Hall"),
    (2, 383996, 3779048, "Glendale Galleria"), (2, 384139, 3778763, "Americana at Brand"),
    (2, 385799, 3770090, "Central Plaza"), (2, 385952, 3769917, "Chinatown Station"),
    (2, 385558, 3769386, "Chinatown Gateway"), (2, 385758, 3769224, "Olvera Street"),
    (2, 382377, 3783108, "Brand Library"), (2, 383704, 3771004, "Echo Park Lake"),
    (2, 384700, 3768975, "Disney Concert Hall"), (2, 384718, 3768508, "Grand Central Market"),
]
DISTRICTS = {"Burbank", "Los Feliz", "Atwater Village", "Eagle Rock", "Highland Park",
             "Echo Park", "Silver Lake", "Glassell Park", "Elysian Valley", "Cypress Park",
             "Lincoln Heights", "Mount Washington", "Koreatown", "Boyle Heights"}


def features():
    areas, ways, labels = [], [], SITES.copy()
    for line in (DATA / "osm.geojsonl").open():
        obj = json.loads(line)
        t, g = obj["properties"], obj["geometry"]
        name = t.get("name", "")
        if g["type"] == "Point":
            if t.get("place") and name in DISTRICTS:
                labels.append((1, *g["coordinates"], name))
            elif t.get("place") in ("suburb", "quarter", "neighbourhood") and name not in (
                    "Chinatown", "Downtown", "New Chinatown"):
                labels.append((4, *g["coordinates"], name))
        elif g["type"] == "Polygon":
            kind = land_class(t)
            if kind:
                areas.append((g, kind))
        elif g["type"] == "LineString":
            style = way_class(t)
            if not style:
                continue
            kind, default = style
            width = number(t.get("width")) or default
            geom = shape(g)
            ways.append((kind, width, t.get("bridge", "no") != "no", geom))
            if t.get("highway") == "motorway" and t.get("ref"):
                name = t["ref"].split(";")[0].replace(" ", "-")
                rank = 3
            elif kind == 11 and name in ("Los Angeles River", "Arroyo Seco", "Verdugo Wash"):
                rank = 2
            elif kind in (14, 15) and name and geom.length > 42:
                rank = 5 if kind == 15 else 6
            else:
                continue
            for distance in np.arange(min(geom.length / 2, 160), geom.length, 400):
                p = geom.interpolate(distance)
                labels.append((rank, p.x, p.y, name))
    return areas, ways, sorted(labels, key=lambda label: label[0])


def pack():
    terrain, surface = raster("terrain.tif"), raster("surface.tif")
    areas, ways, labels = features()
    with (DATA / "land.bin").open("wb") as out:
        out.write(b"PLA1")
        ground(out, terrain, surface, areas)
        streets(out, ways, terrain, surface)
        fields(out, "I", len(labels))
        for rank, x, y, name in labels:
            ascii_name = unicodedata.normalize("NFKD", name.upper())
            text = re.sub("[^A-Z0-9 .+/-]", "", ascii_name).encode("ascii")
            fields(out, "iiBB", round((x-WEST)*100), round((y-SOUTH)*100), rank, len(text))
            out.write(text)


if __name__ == "__main__":
    pack()
    buildings()
    with open("scenes/la/city.bin.gz", "wb") as file, gzip.GzipFile(
            fileobj=file, mode="wb", compresslevel=6, mtime=0) as out:
        for part in ("land.bin", "buildings.bin"):
            with (DATA / part).open("rb") as src:
                shutil.copyfileobj(src, out)
