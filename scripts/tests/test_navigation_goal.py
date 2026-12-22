"""Fixed goal source and validation; no ROS or motion APIs."""
from pathlib import Path
import sys
import tempfile
import unittest
import yaml

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from navigation_goal import DEFAULT_GOAL_FILE, load_map_goal, load_test_conditions, validate_test_start


class GoalTests(unittest.TestCase):
    def test_repository_goal_is_the_verified_neighbor(self):
        self.assertEqual(load_map_goal(DEFAULT_GOAL_FILE),[-2.775159739855212,35.36281214715257,5.799672531258299])

    def test_wrong_frame_missing_fields_and_nonfinite_values_are_rejected(self):
        source=yaml.safe_load(DEFAULT_GOAL_FILE.read_text())
        with tempfile.TemporaryDirectory() as directory:
            p=Path(directory)/'goal.yaml'
            for mutation in ['frame','missing','nan','bool','empty']:
                document=yaml.safe_load(yaml.safe_dump(source))
                if mutation=='frame':document['target']['header']['frame_id']='odom'
                if mutation=='missing':del document['target']['pose']['position']['z']
                if mutation=='nan':document['target']['pose']['position']['z']=float('nan')
                if mutation=='bool':document['target']['pose']['position']['z']=True
                if mutation=='empty':document=None
                p.write_text(yaml.safe_dump(document))
                with self.subTest(mutation=mutation),self.assertRaises(ValueError):load_map_goal(p)

    def test_missing_file_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory,self.assertRaises(ValueError):
            load_map_goal(Path(directory)/'missing.yaml')

    def test_repeatable_start_region_and_limits(self):
        conditions={'start_region':{'frame_id':'map','center':[0.,0.,5.8],'xy_radius_m':.5,'z_tolerance_m':.2},
                    'min_route_length_m':2.,'max_route_length_m':4.}
        with tempfile.TemporaryDirectory()as directory:
            p=Path(directory)/'goal.yaml';document=yaml.safe_load(DEFAULT_GOAL_FILE.read_text());document['test_conditions']=conditions
            p.write_text(yaml.safe_dump(document));loaded=load_test_conditions(p)
            validate_test_start([.3,.3,5.9],loaded)
            for position in [[.4,.4,5.8],[0.,0.,6.1],[float('nan'),0.,5.8]]:
                with self.subTest(position=position),self.assertRaises(ValueError):validate_test_start(position,loaded)
            for field,value in [('xy_radius_m',True),('z_tolerance_m',0),('frame_id','odom')]:
                malformed=yaml.safe_load(yaml.safe_dump(document));malformed['test_conditions']['start_region'][field]=value;p.write_text(yaml.safe_dump(malformed))
                with self.subTest(field=field),self.assertRaises(ValueError):load_test_conditions(p)
            document['test_conditions']['min_route_length_m']=5.;p.write_text(yaml.safe_dump(document))
            with self.assertRaises(ValueError):load_test_conditions(p)
        legacy=DEFAULT_GOAL_FILE.with_name('space10_fixed_goal.yaml')
        self.assertIsNone(load_test_conditions(legacy))


if __name__=='__main__':unittest.main()
