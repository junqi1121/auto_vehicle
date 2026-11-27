#!/usr/bin/env python3
"""Assemble finite reviewed bed polygons from raw curb evidence."""
from workspace_runtime import activate
ROOT=activate()
import json


def main():
 folder=ROOT/'outputs_lawn_boundary'
 evidence=json.loads((folder/'measured_lawn_boundaries.json').read_text())
 front_w=[[-40.,6.2],[-38.,6.05],[-35.,5.9],[-30.,5.7],[-25.,5.45],[-20.,5.2],[-17.,5.05],[-16.,5.0],[-15.25,5.1]]
 front_e=[[-6.5,4.8],[-4.,4.65],[0.,4.45],[4.,4.25],[8.,4.05],[10.,3.95],[11.,3.8],[12.,3.35],[13.,2.9],[14.,2.55],[15.,2.3],[16.,2.1]]
 crossing_w=[[-15.25,5.1],[-15.15,8.],[-15.,12.],[-14.85,16.],[-14.775,18.]]
 crossing_e=[[-6.5,4.8],[-6.6,8.],[-6.6,12.],[-6.6,14.]]
 # Finite top caps are review limits, not physical curb lines. The eastern
 # outer arc follows the observed retaining edge enclosing the planted bed.
 outer_e=[[16.,2.1],[16.2,3.6],[15.8,6.3],[14.9,8.2],[13.8,9.6],[12.3,10.8],
          [10.4,11.8],[8.,12.5],[7.1,13.0],[7.,14.]]
 poly_w=front_w+crossing_w[1:]+[[-31.5,18.],[-31.5,14.5],[-35.,14.65],[-40.,14.8]]
 poly_e=front_e+outer_e[1:]+[[-6.6,14.]]+list(reversed(crossing_e[:-1]))
 config={
  'purpose':'Remove reviewed low-curb planted beds falsely added by per-section trajectory floor completion; keep original point order and both real paved corridors.',
  'pose_xy':[16.48685072120089,-0.38426339595503495],
  'pose_yaw_degrees':174.18,
  'source_map':'pcd2/GlobalMap.pcd','baseline':'outputs_east_access',
  'source_measurements':['outputs_lawn_boundary/measured_lawn_boundaries.json','outputs_lawn_boundary/measured_west_lawn_extension.json','outputs_lawn_boundary/cached_semantic_path_review.json'],
  'scope_polygon_xy':[[-40.2,-1.],[17.,-1.],[17.,18.2],[-40.2,18.2]],
  'boundary_margin_m':.18,
  'protected_paved_polygons_xy':[
   [[-40.2,-1.],[17.,-1.],[17.,1.4],[-40.2,1.4]],
   [[-14.8,5.7],[-7.,5.3],[-7.,18.2],[-14.35,18.2]]
  ],
  'lawn_regions':[
   {'name':'west_planted_bed','polygon_xy':poly_w,
    'physical_curb_polylines_xy':[front_w,crossing_w,[[-40.,14.8],[-35.,14.65],[-31.5,14.5]]],
    'uncertain_boundary_polygons_xy':[
     [[-18.,4.75],[-15.,4.75],[-15.,5.45],[-18.,5.45]],
     [[-40.2,6.0],[-39.7,6.0],[-39.7,14.9],[-40.2,14.9]]
    ],
    'notes':['Near-road ridge can be below 6 cm; low or below-road soil behind the ridge remains planted nonroad.',
             'Western transition is vegetation-occluded near X=-40 +/-1 m; no broad forecourt veto.',
             'Y=18 north cap is a finite review limit beyond existing blue lawn points, not a measured curb.']},
   {'name':'east_planted_bed','polygon_xy':poly_e,
    'physical_curb_polylines_xy':[front_e,crossing_e,outer_e],
    'uncertain_boundary_polygons_xy':[
      [[-6.8,4.5],[-5.8,4.5],[-5.8,5.2],[-6.8,5.2]],
      [[10.7,3.45],[11.8,3.0],[13.8,2.25],[16.3,1.8],[16.3,2.5],[14.,2.85],[12.,3.7],[11.,4.1]]
    ],
    'notes':['Northern X~-6.5 edge is the genuine paved crossing; preserve its interior.',
             'Short curved foreground transition is less directly supported under bushes; retain unknown labels in its wider boundary strip.',
             'Y=14 cap is a finite review limit beyond existing blue interior, not a physical curb.']}
  ],
  'uncertainty_notes':['User confirms this site has a lower curb than prior scenes; no minimum 6 cm height step is imposed.',
   'Reviewed polygons use actual curb continuity, low ridge evidence, camera planting, and cached semantic checks. They do not infer grass from planar height alone.',
   'Geometric guides are manually reviewed evidence-assisted constraints, not a claim of fully automatic lawn recognition.',
   'No additions of blue points in this correction. Uncertain boundary points become label 0/red; reviewed planted interiors label 1/red.'],
 }
 (ROOT/'lawn_boundary_constraint.json').write_text(json.dumps(config,indent=2))
 print('lawn_boundary_constraint.json')

if __name__=='__main__':main()
