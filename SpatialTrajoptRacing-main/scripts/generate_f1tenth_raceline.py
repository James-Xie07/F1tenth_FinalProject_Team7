#!/usr/bin/env python3
"""Map-to-raceline entrypoint, runnable from the cloned repository root."""
import argparse
import logging
import sys
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from spatial_trajopt_racing.f1tenth_pipeline import PipelineError,generate

def main():
    p=argparse.ArgumentParser(description='Automatic F1TENTH racing line from ROS PGM/YAML map')
    p.add_argument('--map',required=True)
    p.add_argument('--yaml',required=True)
    p.add_argument('--config',default='config/f1tenth_config.yaml')
    p.add_argument('--output',default='output')
    p.add_argument('--backend',choices=['auto','native','scipy','cma-offset'])
    p.add_argument('--direction',choices=['auto','cw','ccw'],default='auto',
                   help='Ordered traversal direction in the ROS map frame (CCW = counterclockwise)')
    p.add_argument('--spacing',type=float)
    p.add_argument('--iterations',type=int)
    p.add_argument('--max-velocity',type=float)
    args=p.parse_args()
    logging.basicConfig(level=logging.INFO,format='%(levelname)s: %(message)s')
    try:
        stats=generate(args.map,args.yaml,args.config,args.output,args.backend,args.spacing,args.iterations,args.max_velocity,args.direction)
        print('SUCCESS:',stats)
        return 0
    except (PipelineError,FileNotFoundError,ValueError,KeyError) as e:
        logging.error('%s',e)
        return 2
if __name__=='__main__':
    sys.exit(main())
