import shapely as sh
from shapely.geometry import Polygon


def shp(cs):
    return sh.symmetric_difference_all([Polygon(p) for p in cs.to_polygons() if len(p) > 2])
