"""Generate the Evereiher craft (Eve orbiter + atmospheric entry probe) from installed part definitions.

Based on build_dunamilan.py from github.com/toczler/ksp-dunamilan: same parser, part
templates, launcher and orbiter on the Dunabussard transfer stage, plus a small entry
probe on top. Saved part states are reused from the stock craft bundled with the game.

    python -m evereiher.build_evereiher --ksp "<KSP folder>"
"""
from __future__ import annotations

import copy
import json
import math
import os
import re
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
# Default Steam location on Windows; override with --ksp or the KSP_DIR variable.
KSP = Path(os.environ.get("KSP_DIR", r"C:\Program Files (x86)\Steam\steamapps\common\Kerbal Space Program"))


@dataclass
class Node:
    name: str
    values: list = field(default_factory=list)
    children: list = field(default_factory=list)

    def get(self, key, default=None):
        return next((v for k, v in self.values if k == key), default)

    def set(self, key, value):
        self.values = [(k, v) for k, v in self.values if k != key]
        self.values.append((key, str(value)))

    def nodes(self, name):
        return [n for n in self.children if n.name == name]

    def render(self, depth=0):
        indent = '\t' * depth
        lines = [] if self.name == 'ROOT' else [indent + self.name, indent + '{']
        d = depth if self.name == 'ROOT' else depth + 1
        lines += ['\t' * d + k + ' = ' + v for k, v in self.values]
        for child in self.children:
            lines.extend(child.render(d))
        if self.name != 'ROOT':
            lines.append(indent + '}')
        return lines


def parse(text):
    root = Node('ROOT')
    stack = [root]
    pending = None
    for line in text.splitlines():
        line = line.split('//', 1)[0].strip()
        for token in re.split(r'([{}])', line):
            token = token.strip()
            if not token:
                continue
            if token == '{':
                if pending is None:
                    raise ValueError('Unnamed node')
                n = Node(pending)
                stack[-1].children.append(n)
                stack.append(n)
                pending = None
            elif token == '}':
                stack.pop()
            elif '=' in token:
                k, v = token.split('=', 1)
                stack[-1].values.append((k.strip(), v.strip()))
            else:
                pending = token
    if len(stack) != 1:
        raise ValueError('Unbalanced braces')
    return root


def vector(text):
    return tuple(float(v.strip()) for v in text.split(',')[:3])


def fmt(v):
    return ','.join(f'{x:.9g}' for x in v)


def qmul(a, b):
    x,y,z,w = a
    X,Y,Z,W = b
    return (w*X+x*W+y*Z-z*Y, w*Y-x*Z+y*W+z*X,
            w*Z+x*Y-y*X+z*W, w*W-x*X-y*Y-z*Z)


def rotate(q, v):
    return qmul(qmul(q, (*v, 0)), (-q[0],-q[1],-q[2],q[3]))[:3]


def main(ksp_dir=None):
    ksp = Path(ksp_dir) if ksp_dir else KSP
    configs = {}
    for folder in ['Squad']:
        for path in (ksp / 'GameData' / folder).rglob('*.cfg'):
            try:
                tree = parse(path.read_text(encoding='utf-8-sig', errors='replace'))
            except (ValueError, IndexError):
                continue
            for node in tree.nodes('PART'):
                if node.get('name'):
                    configs[node.get('name').replace('_', '.')] = node

    templates = {}
    # Only bundled stock craft supply saved part states; no downloaded designs.
    for filename in ['Kerbal X.craft', 'ToTheMun.craft', 'AeroEquus.craft',
                     'GDLV3.craft', 'ComSat Lx.craft', 'Science Jr.craft', 'Orbiter 1A.craft']:
        for n in parse((ksp/'Ships/VAB'/filename).read_text(encoding='utf-8-sig', errors='replace')).nodes('PART'):
            key = n.get('part').rsplit('_', 1)[0]
            templates.setdefault(key, n)

    parts = []
    info = []
    identity = (0, 0, 0, 1)

    def add(key, pos, stage=-1, group='orbiter', quat=identity):
        cfg = configs[key]
        template = templates.get(key)
        n = Node('PART')
        if template:
            n.children = copy.deepcopy(template.children)
            n.children = [c for c in n.children if c.name in ('MODULE','RESOURCE','EVENTS','ACTIONS','PARTDATA')]
            cfgmods = {m.get('name') for m in cfg.nodes('MODULE')}
            n.children = [c for c in n.children if c.name != 'MODULE' or c.get('name') in cfgmods]
        else:
            n.children = [Node('EVENTS'), Node('ACTIONS')]
            for module in cfg.nodes('MODULE'):
                n.children.append(Node('MODULE', [('name', module.get('name')), ('isEnabled','True')]))
            n.children += copy.deepcopy(cfg.nodes('RESOURCE'))
        # Older bundled craft omit newer modules such as the Terrier variants.
        saved_modules = {m.get('name') for m in n.nodes('MODULE')}
        for module in cfg.nodes('MODULE'):
            if module.get('name') not in saved_modules:
                n.children.append(Node('MODULE', [('name', module.get('name')), ('isEnabled','True')]))
        ident = 2612060000 + len(parts)
        attrs = dict(part=f'{key}_{ident}', partName='Part', persistentId=ident,
                     pos=fmt(pos), attPos='0,0,0', attPos0=fmt(pos), rot=fmt(quat),
                     attRot=fmt(quat), attRot0=fmt(quat), mir='1,1,1', symMethod='Radial',
                     autostrutMode='Grandparent', rigidAttachment='False', istg=stage,
                     resPri=0, dstg=max(stage,0), sidx=-1, sqor=-1, sepI=-1,
                     attm=0, sameVesselCollision='False', modCost=0, modMass=0, modSize='0,0,0')
        for k,v in attrs.items(): n.set(k,v)
        # Reset saved action bindings, IDs, fuel depletion, and active state.
        def reset(node):
            for k,v in list(node.values):
                if k == 'actionGroup': node.set(k, 'None')
                if k == 'flagURL': node.set(k, 'Squad/Flags/default')
                if k == 'persistentId': node.set(k, '0')
            for child in node.children: reset(child)
        for child in n.children: reset(child)
        for module in n.nodes('MODULE'):
            name = module.get('name')
            if name in ('ModuleEngines','ModuleEnginesFX'):
                for k,v in dict(EngineIgnited='False', engineShutdown='False',
                                stagingEnabled='True', thrustPercentage=100).items(): module.set(k,v)
            if name == 'ModuleAnchoredDecoupler':
                module.set('isDecoupled', 'False')
                module.set('stagingEnabled', 'True')
                module.set('ejectionForcePercent', 100)
            if name == 'ModuleDecouple':
                module.set('isDecoupled','False')
                module.set('stagingEnabled', 'False' if key == 'HeatShield1' else 'True')
            if name == 'ModuleCommand':
                module.set('hibernateOnWarp', 'True')   # saves power during long warps
            if name == 'ModuleParachute':
                module.set('deploymentState','STOWED')
                module.set('stagingEnabled','True')
                module.set('deployAltitude',1000)
                module.set('minAirPressureToOpen',0.01)
            if name == 'ModulePartVariants':
                variant_cfg = next(m for m in cfg.nodes('MODULE') if m.get('name') == name)
                variants = variant_cfg.nodes('VARIANT')
                variant = variant_cfg.get('baseVariant', variants[0].get('name') if variants else '')
                if key == 'engineLargeSkipper.v2': variant = 'Shroud'
                module.set('selectedVariant', variant)
            if name == 'ModuleWheelDeployment':
                module.set('position',0)
                module.set('stateString','Retracted')
                module.set('deployTarget',0)
                for action in module.nodes('ACTIONS'):
                    for a in action.children:
                        if a.name in ('ActionToggle','ToggleAction'):
                            a.set('actionGroup','Gear')
        resource_cfg = {r.get('name'):r for r in cfg.nodes('RESOURCE')}
        for resource in n.nodes('RESOURCE'):
            if resource.get('name') in resource_cfg:
                rc = resource_cfg[resource.get('name')]
                resource.set('amount',rc.get('amount'))
                resource.set('maxAmount',rc.get('maxAmount'))
        parts.append(n)
        info.append(dict(key=key, cfg=cfg, pos=pos, quat=quat, group=group, parent=None))
        return len(parts)-1

    def nodepos(i, name):
        cfg = info[i]['cfg']
        raw = cfg.get('node_stack_'+name)
        for module in cfg.nodes('MODULE'):
            if module.get('name') == 'ModulePartVariants':
                for variant in module.nodes('VARIANT'):
                    if variant.get('name') == module.get('baseVariant'):
                        for nodes in variant.nodes('NODES'):
                            raw = nodes.get('node_stack_'+name, raw)
        if raw is None: raise ValueError(f'Missing {name} on {info[i]["key"]}')
        scale = float(cfg.get('rescaleFactor',1))
        return tuple(x*scale for x in vector(raw))

    def connect(parent, child, pnode=None, cnode=None):
        p,c = parts[parent],parts[child]
        p.values.append(('link',c.get('part')))
        info[child]['parent']=parent
        delta=tuple(a-b for a,b in zip(info[child]['pos'],info[parent]['pos']))
        c.set('attPos',fmt(delta))
        c.set('attPos0',fmt(delta))
        if pnode:
            p.values.append(('attN',pnode+','+c.get('part')))
            c.values.append(('attN',cnode+','+p.get('part')))
        else:
            c.set('attm',1)
            c.values.append(('srfN','srfAttach,'+p.get('part')))

    def stack(parent,key,stage=-1,group='orbiter',up=False, pnode=None):
        pnode = pnode or ('top' if up else 'bottom')
        cnode = 'bottom' if up else 'top'
        cfg = configs[key]
        if cfg.get('node_stack_'+cnode) is None:
            cnode = next(k.removeprefix('node_stack_') for k,v in cfg.values
                         if k.startswith('node_stack_'+cnode))
        childlocal = vector(cfg.get('node_stack_'+cnode))
        scale = float(cfg.get('rescaleFactor',1))
        childlocal=tuple(v*scale for v in childlocal)
        p = info[parent]['pos']
        attachment = nodepos(parent,pnode)
        pos = tuple(a+b-c for a,b,c in zip(p,attachment,childlocal))
        i=add(key,pos,stage,group)
        connect(parent,i,pnode,cnode)
        return i

    def radial(parent,key,offset,quat=identity,stage=-1,group='orbiter'):
        p=info[parent]['pos']
        i=add(key,tuple(a+b for a,b in zip(p,offset)),stage,group,quat)
        connect(parent,i)
        return i

    # Evereiher: the Dunamilan orbiter (transfer stage stays attached as its engine) with
    # an entry probe on top. Orbiter: RC-001S, Z-1k battery with two OX-4L panels,
    # thermometer, barometer and an RA-2 relay dish, radial (the RA-15 of Dunamilan sat on
    # the probe core's top, the probe needs that place). 19.12.2026: first an HG-5, but the
    # sandbox tracking station (250G) and an HG-5 (5M) only reach 1.1 million km; Eve is
    # 4-23 million km away. RA-2 (2G): 22 million km, and it relays the probe's C16-S. Entry probe, released by the autopilot
    # (NOT staged): TD-06, 1.25 m heat shield, Z-200, HECS core, Mk16 parachute, its own
    # thermometer and barometer. Shield down = shield first when the probe enters Eve's air.
    def yaw(deg):
        a=math.radians(deg)
        return (0,math.sin(a/2),0,math.cos(a/2))

    def pitch_x(deg):
        a=math.radians(deg)
        return (math.sin(a/2),0,0,math.cos(a/2))

    def around(r,deg,y):
        a=math.radians(deg)
        return (r*math.sin(a),y,r*math.cos(a))

    probe=add('probeStackSmall',(0,28,0),group='orbiter')
    release=stack(probe,'Decoupler.0',group='probe',up=True)
    # 19.12.2026, first Eve entry test (3.7 km/s, shield first, SAS held 180 deg):
    # behind the 0.625 m shield the HECS (max 1,200 K) still overheated at 76 km
    # and exploded. Now a 1.25 m shield under the 0.625 m probe (covers it
    # completely, 2.3x more area per ton -> brakes higher in thinner air), and
    # the Z-200 (2,000 K) between shield and HECS.
    shield=stack(release,'HeatShield1',group='probe',up=True)
    probe_battery=stack(shield,'batteryBankMini',group='probe',up=True)
    probe_core=stack(probe_battery,'probeCoreHex',group='probe',up=True)
    chute=stack(probe_core,'parachuteSingle',group='probe',up=True)
    # Not staged: in the game an unstaged part with staging enabled still lands in a new
    # stage 0 (seen on the pad 19.12.2026: TD-06, heat shield and Mk16 all in stage 0).
    for i in (release,shield,chute):
        for m in parts[i].nodes('MODULE'):
            if m.get('name') in ('ModuleDecouple','ModuleParachute','ModuleAblator'):
                m.set('stagingEnabled','False')
    radial(probe_core,'sensorThermometer',around(.32,0,0.0),yaw(0),group='probe')
    radial(probe_core,'sensorBarometer',around(.32,180,0.0),yaw(180),group='probe')
    # C16-S (19.12.2026): the probe sends its surface science home itself (the TD-06 cuts
    # it off from the orbiter's relay). Attach normal -y like the RA-2 -> same rotation.
    radial(probe_core,'SurfAntenna',around(.32,90,0.0),qmul(yaw(90),pitch_x(90)),group='probe')
    battery=stack(probe,'batteryBank',group='orbiter')
    radial(battery,'sensorThermometer',around(.63,0,0.0),yaw(0),group='orbiter')
    radial(battery,'sensorBarometer',around(.63,180,0.0),yaw(180),group='orbiter')
    fairing=stack(battery,'fairingSize1',3,'transfer')
    transfer=stack(fairing,'fuelTank.long',group='transfer')
    # 19.12.2026: on the Z-4K inside the fairing the +x panel broke at every
    # fairing jettison once the probe had its 1.25 m shield (2, 3 pieces and
    # clamshell alike, 62 km). Now on the transfer tank below the fairing base:
    # folded panels take the airflow, no fairing piece passes there. Same
    # angles as before, so the sun-facing roll stays valid.
    for angle in (90,270):
        radial(transfer,'solarPanels4',around(.63,angle,0.0),yaw(angle-90),group='transfer')
    # RA-2 on the tank too (19.12.2026, spotted in a test flight: the dish poked
    # out of the fairing - on the Z-4K it pierced the fairing, likely
    # what hit the +x panel at every jettison). At 180 deg: behind the panel
    # faces (+z faces the Sun), no shade. Fixed dish, the airflow does not hurt it.
    # Attach normal is local -y, so local +y must point outwards: pitch +90 (y -> z), then yaw.
    tilt=pitch_x(90)
    assert all(abs(a-b)<1e-9 for a,b in zip(rotate(tilt,(0,1,0)),(0,0,1)))
    radial(transfer,'RelayAntenna5',around(.63,180,0.0),qmul(yaw(180),tilt),group='transfer')
    t_engine=stack(transfer,'liquidEngine3.v2',2,'transfer')
    core_sep=stack(t_engine,'Decoupler.1',2,'core')
    adapter=stack(core_sep,'largeAdapter',group='core')
    core1=stack(adapter,'Rockomax32.BW',group='core')
    core2=stack(core1,'Rockomax32.BW',group='core')
    core_engine=stack(core2,'engineLargeSkipper.v2',5,'core')

    # Fairing shape: from the fairing base up to the top of the parachute (computed
    # below). Inside only the Z-4K with its sensors and the probe (1.25 m shield);
    # panels and RA-2 sit on the tank below (19.12.2026). Wide bottom kept (harmless,
    # the 2.5 m core below is wider anyway).
    chute_top=max(x['pos'][1] for x in info if x['key']=='parachuteSingle')+.25
    payload=chute_top-info[fairing]['pos'][1]
    profile=[(0,.75),(.15,1.2),(.6,1.2),(round(payload-.9,2),1.0),(round(payload-.3,2),.7),
             (round(payload+.2,2),.45),(round(payload+.45,2),.2)]
    module=next(m for m in parts[fairing].nodes('MODULE') if m.get('name')=='ModuleProceduralFairing')
    module.children=[c for c in module.children if c.name!='XSECTION']
    for h,r in profile:
        module.children.append(Node('XSECTION',[('h',f'{h:g}'),('r',f'{r:g}')]))
    # 19.12.2026: with the 1.25 m probe shield a fairing half broke the +x OX-4L
    # panel at jettison (62 km, three of four ascents; three pieces pushed harder
    # did not cure it; the panels moved to the transfer tank, see there).
    # Clamshell kept: every piece swings outwards about its base.
    module.set('nArcs',3)
    module.set('useClamshell','True')
    module.set('fsm','st_idle')

    # Launcher identical to Munfalke 1 (so its tested ascent logic applies).
    for sign in (-1,1):
        dec=radial(core2,'radialDecoupler',(sign*1.25,1.0,0),
                   identity if sign<0 else (0,1,0,0),4,'booster')
        booster=radial(dec,'solidBooster1-1',(sign*.84,.7,0),
                       (0,sign*math.sqrt(.5),0,math.sqrt(.5)),5,'booster')
        stack(booster,'noseCone',group='booster',up=True)
        for side in (-1, 1):
            a = sign * side * math.pi / 4
            q = qmul((0, math.sin(a/2), 0, math.cos(a/2)), (0, 0, -sign*math.sqrt(.5), math.sqrt(.5)))
            if side < 0:
                q = qmul(q, (0, 1, 0, 0))
            radial(booster, 'sepMotor1', (sign*.44, 0, side*.44), q, 4, 'booster')
    # Two launch clamps between the boosters: ground power while the rocket waits
    # on the pad for the transfer window (the solar panels are inside the fairing,
    # the battery alone would be empty after a few days of time warp). Released at liftoff.
    for angle in (0,180):
        q=yaw(angle+180)
        clamp=radial(core2,'launchClamp1',around(1.25+.352,angle,0),q,5,'clamp')
        module=next(m for m in parts[clamp].nodes('MODULE') if m.get('name')=='LaunchClamp')
        module.set('towerRot',fmt((-q[0],-q[1],-q[2],q[3])))   # keeps the tower vertical
    for angle in (45,135,225,315):
        a=math.radians(angle)
        radial(core2,'R8winglet',(-1.65*math.cos(a),-1.1,1.65*math.sin(a)),yaw(angle),group='core')

    bottom=min(info[core_engine]['pos'][1]-1.362,
               *(x['pos'][1]-3.914617 for x in info if x['key']=='solidBooster1-1'))
    shift=1.5-bottom
    for i,n in enumerate(parts):
        p=info[i]['pos']; p=(p[0],p[1]+shift,p[2]); info[i]['pos']=p; n.set('pos',fmt(p))
    parts[probe].set('attPos0',parts[probe].get('pos'))

    identifiers={p.get('part') for p in parts}
    assert len(identifiers)==len(parts)
    assert sum(x['parent'] is not None for x in info)==len(parts)-1
    for i,p in enumerate(parts):
        cfgmods={m.get('name') for m in info[i]['cfg'].nodes('MODULE')}
        for m in p.nodes('MODULE'):
            assert m.get('name') in cfgmods, (info[i]['key'],m.get('name'))
        for k,v in p.values:
            if k=='link': assert v in identifiers
            if k in ('attN','srfN'): assert v.split(',')[1] in identifiers
        if info[i]['parent'] is not None:
            assert info[i]['parent']<i
    stage_names={5:'Skipper + 2 Thumper: launch',4:'Separate boosters + ignite 4 Sepratrons',
                 3:'Jettison payload fairing (above the atmosphere)',
                 2:'Separate core + ignite the orbiter Terrier'}
    active_stages={int(p.get('istg')) for p in parts if int(p.get('istg'))>=0}
    assert active_stages==set(stage_names), active_stages

    densities={'LiquidFuel':.005,'Oxidizer':.005,'SolidFuel':.0075,
               'MonoPropellant':.004,'Ablator':.001,'ElectricCharge':0}
    masses={g:{'wet':0.,'dry':0.,'propellant':0.} for g in ('probe','orbiter','transfer','core','booster')}
    for p,x in zip(parts,info):
        if x['group']=='clamp':
            continue      # stays on the ground
        mass=float(x['cfg'].get('mass',0))
        resources={r.get('name'):float(r.get('amount',0)) for r in p.nodes('RESOURCE')}
        wet=mass+sum(v*densities.get(k,0) for k,v in resources.items())
        prop=sum(resources.get(k,0)*densities[k] for k in ('LiquidFuel','Oxidizer','SolidFuel'))
        g=masses[x['group']];g['wet']+=wet;g['dry']+=wet-prop;g['propellant']+=prop
    land={k:masses['orbiter'][k]+masses['probe'][k] for k in ('wet','dry','propellant')}; trans=masses['transfer']; core=masses['core']; boost=masses['booster']
    landwet=land['wet']; transwet=landwet+trans['wet']; corewet=transwet+core['wet']; wet=corewet+boost['wet']
    dv=lambda isp,w,p:isp*9.80665*math.log(w/(w-p))
    coreflow=650/(320*9.80665); boostflow=600/(210*9.80665)
    ascent_solid = boost['propellant'] - 4*8*.0075
    boosttime=ascent_solid/boostflow
    usedcore=coreflow*boosttime
    boostdv=1250/(coreflow+boostflow)*math.log(wet/(wet-ascent_solid-usedcore))
    coredv=dv(320,corewet-usedcore,core['propellant']-usedcore)
    probe=masses['probe']
    report={'craft':'Evereiher','part_count':len(parts),'crew':0,'mass_t':round(wet,3),
            'sea_level_launch_twr':round((650*280/320+600*175/210)/(wet*9.80665),2),
            'orbiter_dry_mass_t':round(land['dry']+trans['dry']-probe['dry'],3),
            'entry_probe_mass_t':round(probe['wet'],3),
            'fairing':{'profile_h_r_m':profile,'measured_in_game':False},
            'ideal_vacuum_delta_v_m_s':{'parallel_booster_burn':round(boostdv),
                'remaining_core':round(coredv),
                'orbiter_with_probe':round(dv(345,transwet,trans['propellant']))},
            'needed_m_s':{'ejection':1117,'corrections':100,'capture_120_x_1000_km':910,
                          'probe_release_lower_and_raise_periapsis':150,'reserve':100,
                          'source':'Evereiher concept (transfer planner, worse of the first two windows) + own estimate'},
            'masses_t':masses,'stages':stage_names,
            'validation':'Static checks by this script only; not yet loaded or flown in the game.'}
    d=report['ideal_vacuum_delta_v_m_s']; need=report['needed_m_s']
    assert report['sea_level_launch_twr']>1.3
    assert d['orbiter_with_probe'] > 1.15*sum(v for v in need.values() if isinstance(v,(int,float))), d
    craft=Node('ROOT', [('ship','Evereiher'),('version','1.12.5'),
        ('description','Eve orbiter (aerobraking) with an atmospheric entry probe, on the Munfalke 1 launcher with the Dunabussard transfer stage as its engine, flown by kRPC (github.com/toczler/ksp-evereiher). Stages: 5 launch (2 launch clamps for ground power), 4 boosters, 3 fairing, 2 core off + Terrier. The probe decoupler and parachute are not staged: the autopilot fires them.'),
        ('type','VAB'),('size',fmt((6, max(x['pos'][1] for x in info)+1,4))),
        ('steamPublishedFileId','0'),('persistentId','2612060999'),('rot','0,0,0,1'),
        ('missionFlag','Squad/Flags/default'),('vesselType','Probe')],parts)
    output='\n'.join(craft.render())+'\n'
    assert len(parse(output).nodes('PART'))==len(parts)
    out=ROOT/'craft';out.mkdir(exist_ok=True)
    (out/'Evereiher.craft').write_text(output,encoding='utf-8')
    (out/'Evereiher-checks.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2))


if __name__=='__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ksp', help='KSP installation directory')
    args = parser.parse_args()
    main(args.ksp)
