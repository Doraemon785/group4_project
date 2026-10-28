"""Simulator fixture only; perception and mission never import these world poses."""
from copy import deepcopy
from .gazebo_pick import world_tree


def add_workstations(world, scale):
    # Workstations keep metric dimensions when the course is scaled.
    config={'box':{'center':[3.70*scale[0],-3.02*scale[1],.13],'size':[.15,.20,.22]},
            'cube':{'center':[3.65*scale[0],-3.02*scale[1],.255],
                    'side':.03,'mass':.01,'friction':1.2,'color':'1 0.85 0 1'}}
    # Exactly 25 mm from the near face, independent of the course scaling.
    config['cube']['center'][0]=config['box']['center'][0]-.05
    fixture=world_tree(config).find('world')
    box=fixture.find("model[@name='support_box']");box.set('name','pick_box');world.append(box)
    world.append(fixture.find("model[@name='pick_cube']"))
    place=deepcopy(box);place.set('name','place_box')
    place.find('pose').text=f'{4.19*scale[0]} {2.55*scale[1]} .13 0 0 1.57079632679'
    world.append(place)
