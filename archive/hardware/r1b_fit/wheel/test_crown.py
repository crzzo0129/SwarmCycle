"""Meridian, measurement and support invariants. Only the standard library is needed."""
from dataclasses import replace
import math
import unittest
if __package__:
    from .crown import Crown
    from .screen import screen
else:
    from crown import Crown
    from screen import screen


class CrownTests(unittest.TestCase):
    def setUp(self):
        self.p = Crown()

    def test_extents_and_curvature(self):
        p = self.p
        self.assertEqual(p.point(0),(0.,76.))
        self.assertEqual(p.point(math.pi/2),(23.,p.side_r))
        self.assertAlmostEqual(p.radius(15),73.6969600708)
        points = [p.radius(j/10) for j in range(231)]
        self.assertTrue(all(a>b for a,b in zip(points,points[1:])))
        for j,y in enumerate(range(-23,24)):
            self.assertAlmostEqual(p.radius(y),p.radius(-y))
        self.assertGreater(p.side_r,p.rim_radius)
        self.assertGreater(p.join_y,15)
        for pitch,radius,phase in p.pockets():
            self.assertGreater(pitch-radius,p.rim_radius)
            self.assertLess(pitch+radius,p.side_r)

    def test_tangent_shoulders(self):
        for p in (self.p,replace(self.p,crown_radius=44.,shoulder_radius=6.)):
            a = p.transition
            u,v = p.point(a)
            self.assertAlmostEqual(u,p.side_y+p.shoulder_radius*math.sin(a))
            self.assertAlmostEqual(v,p.side_r+p.shoulder_radius*math.cos(a))
            for side in (-1,1):
                dx = side*1e-5
                self.assertAlmostEqual((p.radius(u+dx)-v)/dx,-math.tan(a),places=5)
            self.assertNotEqual(p.radius(0),p.radius(.1))

    def test_contact(self):
        p = self.p
        for angle in (0,1,10,15,20,math.degrees(p.transition),22,27,30):
            l,r = p.contact(-angle),p.contact(angle)
            self.assertAlmostEqual(l["tire_y_mm"],-r["tire_y_mm"])
            self.assertAlmostEqual(l["world_y_from_axle_mm"],-r["world_y_from_axle_mm"])
            self.assertAlmostEqual(l["axle_height_mm"],r["axle_height_mm"])
            self.assertAlmostEqual(p.radius(r["tire_y_mm"]),r["rolling_radius_mm"])
            a = math.radians(angle)
            # A tangent plane supports every sample on both arcs.
            for k in range(-115,116):
                h = p.radius(k/5)*math.cos(a)-k/5*math.sin(a)
                self.assertLessEqual(h,r["axle_height_mm"]+1e-9)
        self.assertEqual(p.contact(0)["axle_height_mm"],76.)
        self.assertEqual(p.contact(20)["zone"],"crown")
        self.assertEqual(p.contact(22)["zone"],"shoulder")

    def test_measurement_inversion(self):
        for p in (self.p,replace(self.p,crown_radius=46.)):
            data = dict(diameter=p.diameter,width=p.width,diameter_at_plus_15=2*p.radius(15),
                        diameter_at_minus_15=2*p.radius(-15))
            self.assertEqual(screen(data)["inferred_crown_radii_mm"]["candidate_radius_mm"],p.crown_radius)
            self.assertTrue(screen(data | {"diameter_at_plus_15":152})["review"])
        self.assertNotIn("inferred_crown_radii_mm",screen({"width":46,"diameter":152}))

    def test_fail_closed(self):
        for overrides in ({"crown_radius":23},{"shoulder_radius":25},{"diameter":90},
                          {"width":-5},{"crown_radius":math.nan}):
            with self.assertRaises(ValueError):
                replace(self.p,**overrides)
        with self.assertRaises(ValueError):
            self.p.radius(23.1)
        with self.assertRaises(ValueError):
            self.p.contact(91)


if __name__=="__main__":
    unittest.main()
