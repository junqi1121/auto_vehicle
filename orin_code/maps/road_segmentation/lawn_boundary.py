"""Apply reviewed planted-bed boundaries after all road hypotheses are merged.

Being flat or below the road does not make planted soil a road. The caller
supplies locally reviewed bed polygons and physical curb traces, leaving real
paved openings out of those polygons. This module never infers grass from Z.
"""


def apply_lawn_boundary(points, before, config):
    """Return labels, reason, region index, and scope for a bounded batch.

    Reason 1: old blue in a reviewed planted-bed interior -> nonroad red.
    Reason 2: old blue at an observed/uncertain boundary band -> unknown red.
    Previously red points and every point outside the finite scope are retained.
    End caps of the review polygons are not treated as physical curb lines.
    """
    import numpy as np
    from geometry_pipeline import inside_polygons
    from curved_curb_barrier import project_curved_curb
    xy = points[:, :2]
    scope = inside_polygons(xy, [config['scope_polygon_xy']])
    protected = inside_polygons(xy, config.get('protected_paved_polygons_xy', []))
    oldblue = (before == 2) & scope & ~protected
    active = np.flatnonzero(oldblue)
    active_xy = xy[active]
    planted = np.zeros(len(points), bool)
    uncertain = np.zeros(len(points), bool)
    region_index = np.zeros(len(points), np.uint8)
    for index, region in enumerate(config['lawn_regions'], 1):
        interior = np.zeros(len(points), bool)
        interior[active] = inside_polygons(active_xy, [region['polygon_xy']])
        band = np.zeros(len(points), bool)
        margin = float(region.get('boundary_margin_m', config.get('boundary_margin_m', .15)))
        for chain in region.get('physical_curb_polylines_xy', []):
            projection = project_curved_curb(active_xy, chain)
            band[active] |= projection['in_range'] & (projection['distance'] <= margin)
        for polygon in region.get('uncertain_boundary_polygons_xy', []):
            band[active] |= inside_polygons(active_xy, [polygon])
        planted |= interior
        uncertain |= band
        region_index[interior | band] = index
    after = before.copy()
    reason = np.zeros(len(points), np.uint8)
    after[planted] = 1; reason[planted] = 1
    after[uncertain] = 0; reason[uncertain] = 2
    return after, reason, region_index, scope
