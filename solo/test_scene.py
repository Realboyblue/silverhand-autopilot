import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'independent'))
from network import Network
from scene import Scene,RecordedStrips
from surface import Surface


def lane(key,y=0,height=1,grade=0,width=5):
    return dict(id=key,group=1,width=width,flags=17,exits=[],incoming=[],
                points=[[-20,y,height],[20,y,height+40*grade]])


class SceneTests(unittest.TestCase):
    def test_transient_empty_strip_needs_independent_repeats(self):
        road=SimpleNamespace(end=0,p=[0j],f=[1],deck=[1])
        def row(stamp,height):
            return ' '.join(map(str,[1,23,51,0,stamp]+[height,0]*9+[26,51]))
        empty=row(1,-999)
        valid=row(2,1)
        for later in ([valid],[valid,valid],[valid,row(3,1.2)],[valid,row(3,-999)]):
            obs=RecordedStrips(road,[empty,*later])
            self.assertEqual(obs.sample(0,1,1,1,False)[0],-999)
        for pose,expected in [((.18,1.05),1),((.18,3),-999),((.8,1),-999)]:
            obs=RecordedStrips(road,[empty,valid],[pose])
            self.assertEqual(obs.sample(0,1,1,1,False)[0],expected)
        obs=RecordedStrips(road,[empty,valid,row(3,1.01)])
        self.assertEqual(obs.sample(0,1,1,1,False)[0],1.01)
        seen=set()
        self.assertFalse(obs.first_miss(0,-1,1,seen))
        self.assertFalse(obs.first_miss(0,1,5,seen))
        self.assertTrue(obs.first_miss(0,1,1,seen))
        self.assertFalse(obs.first_miss(0,1,1,seen))
        self.assertTrue(obs.first_miss(0,1,1,set()))
        wall=RecordedStrips(road,[empty,valid,row(3,-997)])
        self.assertEqual(wall.sample(0,1,1,1,True)[0],-997)

    def test_partial_dropout_keeps_direct_obstacle_evidence(self):
        road=SimpleNamespace(end=0,p=[0j],f=[1],deck=[1])
        def row(t,heights):
            cells=[v for h in heights for v in (h,0)]
            return ' '.join(map(str,[1,23,51,0,t,*cells,26,51]))
        first=[1,1,-997,-998,-999,-999,1.,1.,1.]
        obs=RecordedStrips(road,[row(1,first),row(2,[1]*9),row(3,[1]*9)])
        self.assertEqual(obs.first_miss(0,1,1,set()),(4,5))
        self.assertEqual(obs.sample(0,1,1,1,True)[0],1.)
        self.assertEqual(obs.sample(-1.6j,1,1,1,True)[0],-998.)
        self.assertEqual(obs.sample(-3.2j,1,1,1,True)[0],-997.)

    def test_agreeing_strip_heights_only_correct_supported_native_cells(self):
        road=SimpleNamespace(end=0,p=[0j],f=[1],deck=[1])
        def observed(other=.8,interleaved=None,width=5):
            heights=[.8]*9
            heights[5]=other
            def row(tag,values):
                cells=[v for h in values for v in (h,0)]
                return ' '.join(map(str,[1,23,51,tag,1,*cells,26,51]))
            lines=[row(0,heights)]
            if interleaved is not None:
                lines.append(row(-1,[interleaved]*9))
            obs=RecordedStrips(road,lines)
            return Scene(Network([lane(1,width=width)]),observations=obs)
        scene=observed()
        # Native elevation is 20 cm high. Finer probes between two matching
        # hits should not fabricate a kerb or a row of isolated point hits.
        self.assertEqual([scene.ground(k*.2j,1) for k in range(-8,9)],[.8]*17)
        self.assertEqual(scene.ground(.5+.8j,1),1.)
        self.assertEqual(scene.ground(.8j,1,tolerance=.1),1.)
        self.assertEqual(observed(width=1.).ground(.8j,1),-999.)
        for endpoint in (1.,-999.,-997.,-998.):
            self.assertEqual(observed(endpoint).ground(.8j,1),1.)
        for middle in (1.,-999.,-997.,-998.):
            scene=observed(interleaved=middle)
            self.assertEqual(scene.strip(.8j,1,1)[4][0],middle)
            self.assertEqual(scene.ground(.4j,1),1.)

    def test_terminal_strips_follow_final_tangent_and_grade(self):
        road=SimpleNamespace(end=6,p=[1j*k for k in range(7)],f=[1j]*7,
                             deck=[1+.06*k for k in range(7)])
        def row(code,h):
            return ' '.join(map(str,[1,23,51,code,1]+[h,0]*9+[26,51]))
        obs=RecordedStrips(road,[row(22000,.73),row(22016,1.69),
                                 row(-22017,1.70),row(22017,1.75),row(25001,1.2)])
        self.assertEqual(obs.sample(-2j,1j,.88,.3,True)[0],.73)
        self.assertEqual(obs.sample(14j,1j,1.84,.3,True)[0],1.69)
        self.assertEqual(obs.sample(14j-.8,1j,1.84,.3,True)[0],1.70)
        self.assertIsNone(obs.sample(15j,1j,1.9,.3,True))
        self.assertIsNone(obs.sample(14j,1j,5.,5.,True))

    def test_negative_coordinates_and_elevation(self):
        scene=Scene(Network([lane(1,height=11,grade=.12)]))
        self.assertAlmostEqual(scene.ground(-17-2j,11),11.36)
        self.assertAlmostEqual(scene.ground(-8,12),12.44)
        self.assertEqual(scene.ground(-5+2.501j,11),-999)
        self.assertEqual(scene.ground(-20.1,11),-999)
        row=scene.strip(0,1j,13)
        self.assertEqual(len(row),9)
        for j,(h,m) in enumerate(row):
            self.assertAlmostEqual(h,13.4-.12*1.6*(j-4))
            self.assertAlmostEqual(m,-.12)

    def test_stacked_and_opposite(self):
        scene=Scene(Network([lane(1),lane(2,height=12),lane(3,7)]))
        self.assertEqual(scene.ground(0,11),12)
        self.assertEqual(scene.ground(0,2),1)
        self.assertEqual(scene.ground(0,7,tolerance=3),-999)
        self.assertEqual(scene.ground(3j,1),-999)
        self.assertEqual(scene.ground(6j,1),1)
        forward=scene.strip(0,1,1)
        self.assertEqual(forward[::-1],scene.strip(0,-1,1))
        self.assertEqual(forward[6],(-999.,0.))
        self.assertEqual(forward[7],(1.,0.))

    def test_mesh_taper_and_boundary(self):
        record=lane(1)
        record['polygon']=[[-20,2],[20,1],[20,-2],[-20,-2]]
        scene=Scene(Network([record]))
        self.assertEqual(scene.ground(1.5j,1),1)
        self.assertEqual(scene.ground(1.6j,1),-999)
        self.assertEqual(scene.ground(-15+1.6j,1),1)
        self.assertEqual(scene.ground(15+1.6j,1),-999)

    def test_stationary_survey_and_posts(self):
        job='1 2 0 0 1 3 2 .8'
        cells=['1.07 0 0','-999','1.07 0 0 1.6 0','1.07 0 0','1.07 0 0','1.07 0 0']
        survey=Surface([job]+cells+[job])
        scene=Scene(Network([lane(1),lane(2,height=9)]),surveys=(survey,))
        self.assertEqual(scene.ground(0,1),1.07)
        self.assertEqual(scene.ground(.8,1),-999)
        self.assertEqual(scene.ground(1.6,1),-997)
        self.assertEqual(scene.ground(1.6,9),9)
        self.assertEqual(scene.ground(4.,1),1.)

    def test_recorded_world_and_ray(self):
        road=SimpleNamespace(end=0,p=[0j],f=[1],deck=[1])
        def row(tag,heights):
            return [tag,1]+[v for h in heights for v in (h,0)]
        line=[1,23,51]+row(0,[1]*4+[-997,1,1.03,1,-999])+row(-1,[1.1]*9)+[26,51]
        obs=RecordedStrips(road,[' '.join(map(str,line))])
        scene=Scene(Network([lane(1),lane(2,height=9)]),observations=obs)
        self.assertEqual(scene.ground(0,1),1)
        self.assertEqual(scene.strip(0,1,1)[4],(-997,0.))
        self.assertEqual(scene.strip(0,-1,1)[4],(1,0.))
        self.assertEqual(scene.ground(3.2j,1),1.03)
        self.assertEqual(scene.ground(3.2j,9),-999)
        self.assertEqual(scene.ground(.8j,1),1.1)
        self.assertEqual(scene.ground(0,9),9)
        with self.assertRaises(ValueError):
            RecordedStrips(road,[' '.join(map(str,line[:-1]))])

    def test_linked_tangent_crack(self):
        a,b=lane(1),lane(2)
        a['points']=[[-20,0,1],[0,0,1]]
        b['points']=[[0,0,1],[20,2,1]]
        point=.04-1.2j
        self.assertEqual(Scene(Network([a,b])).ground(point,1),-999)
        a['exits']=[[2,255,0,20,0]]
        b['incoming']=[1]
        net=Network([a,b])
        self.assertAlmostEqual(Scene(net).ground(point,1),1)
        self.assertEqual(Scene(net).ground(.04-2.7j,1),-999)
        b['points']=[[0,0,1.25],[20,2,1.25]]
        self.assertEqual(Scene(Network([a,b])).ground(point,1),-999)

    def test_parallel_road_crack(self):
        a,b=lane(1),lane(2,5.18)
        point=2.58j
        self.assertEqual(Scene(Network([a,b])).ground(point,1),1)
        self.assertEqual(Scene(Network([a,lane(2,5.4)])).ground(point,1),-999)
        self.assertEqual(Scene(Network([a,lane(2,5.18,1.2)])).ground(point,1),-999)
        b['group']=2
        self.assertEqual(Scene(Network([a,b])).ground(point,1),-999)
        b['group']=1
        b['points'].reverse()
        self.assertEqual(Scene(Network([a,b])).ground(point,1),-999)

    def test_width_only_curve_is_continuous_with_bounded_exterior(self):
        record=lane(1)
        record['points']=[(-10,0,1),(0,0,1),(10,2,1)]
        scene=Scene(Network([record]))
        self.assertEqual(scene.ground(.18-2j,1),1)
        self.assertEqual(scene.ground(.28-2.8j,1),-999)

    def test_actual_polygon_edges_on_parallel_bend(self):
        # Both centres are less than half a nominal width from the
        # sample. The two actual polygons leave a 1 cm seam.
        a,b=lane(1),lane(2,4.99,1.01)
        a['polygon']=[[-20,2.49],[20,2.49],[20,-2.5],[-20,-2.5]]
        b['polygon']=[[-20,7.49],[20,7.49],[20,2.5],[-20,2.5]]
        point=2.495j
        def sample(record):
            return Scene(Network([a,record])).ground(point,1)
        self.assertAlmostEqual(sample(b),1.005)
        self.assertEqual(sample(dict(b,group=2)),-999)
        self.assertEqual(sample(dict(b,flags=49)),-999)
        self.assertEqual(sample(dict(b,flags=689)),-999)
        self.assertEqual(sample(lane(2,5.01)),-999)
        self.assertEqual(sample(dict(b,points=[[-20,4.99,1.10],[20,4.99,1.10]])),-999)
        self.assertEqual(sample(dict(b,points=b['points'][::-1],
            polygon=[[20,2.5],[-20,2.5],[-20,7.49],[20,7.49]])),-999)
        wide=dict(b,polygon=[[-20,7.49],[20,7.49],[20,2.55],[-20,2.55]])
        self.assertEqual(sample(wide),-999)
