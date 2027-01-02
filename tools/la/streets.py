"""Extract clipped metric OSM geometry, preserving multipolygon holes and way tags.

Usage: python tools/la/streets.py build/la/osm/socal-261231.osm.pbf > build/la/osm.geojsonl
Source: https://download.geofabrik.de/north-america/us/california/socal/socal-261231.osm.pbf
For a fresh extract use socal-latest.osm.pbf in the same directory.
© OpenStreetMap contributors, ODbL 1.0, https://www.openstreetmap.org/copyright
"""
import json
import sys

import osmium
import pyproj
import shapely

bounds = (377000, 3767000, 393000, 3785000)
project = pyproj.Transformer.from_crs(4326, 32611, always_xy=True)
clip = shapely.box(*bounds)
region = shapely.box(*project.transform_bounds(*bounds, direction="INVERSE"))
shapely.prepare(region)
factory = osmium.geom.WKBFactory()
lines = {"highway", "railway", "waterway", "aeroway"}
areas = {"landuse", "leisure", "natural", "amenity", "water", "area:highway", "tourism"}
keys = osmium.filter.KeyFilter(*lines, *areas, "place", "man_made")


def geometry(obj):
    tags = obj.tags
    if obj.is_node():
        if ("place" in tags or tags.get("railway") in ("station", "halt")
                or tags.get("natural") in ("peak", "tree")):
            return shapely.Point(obj.lon, obj.lat)
    elif obj.is_way():
        if (any(k in tags for k in lines) and tags.get("area") != "yes"
                and tags.get("waterway") != "riverbank" and "water" not in tags):
            return shapely.from_wkb(factory.create_linestring(obj))
    elif obj.is_area() and "building" not in tags and tags.get("area") != "no":
        if (any(k in tags for k in areas) or tags.get("area") == "yes"
                or tags.get("waterway") == "riverbank" or tags.get("man_made") == "bridge"):
            return shapely.from_wkb(factory.create_multipolygon(obj))


def emit(geom, tags):
    if geom.is_empty:
        return
    if hasattr(geom, "geoms"):
        for part in geom.geoms:
            emit(part, tags)
    else:
        print(json.dumps({"type": "Feature", "properties": dict(tags),
                          "geometry": geom.__geo_interface__}, separators=(",", ":")))


def extract(path):
    for obj in osmium.FileProcessor(path).with_areas(keys).with_filter(keys):
        try:
            geom = geometry(obj)
        except (osmium.InvalidLocationError, RuntimeError):
            continue  # Missing nodes or ways with fewer than two distinct locations.
        if geom is None or not region.intersects(geom):
            continue
        metric = shapely.transform(geom, project.transform, interleaved=False)
        if not metric.is_valid:
            metric = shapely.make_valid(metric)
        emit(shapely.set_precision(metric.intersection(clip), 0.01), obj.tags)


if __name__ == "__main__":
    extract(sys.argv[1])
