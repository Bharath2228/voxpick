import xml.etree.ElementTree as ET

from arduinobot_vision.products import PRODUCTS
from arduinobot_vision.training_world import COPIES, make_training_world

ORDER_WORLD = """<sdf version="1.6"><world name="order_world">
<model name="table"><link name="link"><collision name="c"/><visual name="v"/></link></model>
<include><uri>model://coffee_can</uri></include>
</world></sdf>"""
ROBOT = """<robot name="r">
<joint name="top_camera_joint"><origin xyz="0 1.3 2.2" rpy="0 1.57 0"/></joint>
<gazebo><sensor name="top_camera_sensor"><camera><horizontal_fov>1.2</horizontal_fov>
<image><width>1280</width><height>960</height></image></camera></sensor></gazebo></robot>"""


def make_world(tmp_path):
    path = tmp_path / 'order_world.sdf'
    path.write_text(ORDER_WORLD)
    return ET.fromstring(make_training_world(path, ROBOT)).find('world')


def test_labels_follow_the_product_order(tmp_path):
    world = make_world(tmp_path)
    labels = {model.get('name'): int(model.find('plugin/label').text)
              for model in world.findall('model') if model.find('plugin') is not None}

    assert len(labels) == COPIES * len(PRODUCTS)
    for number, product in enumerate(PRODUCTS, start=1):
        assert all(labels[f'{product}_{copy}'] == number for copy in range(COPIES))


def test_labeling_camera_matches_the_robots_camera(tmp_path):
    camera = make_world(tmp_path).find('model[@name="labeling_camera"]')

    assert camera.find('pose').text == '0 1.3 2.2 0 1.57 0'
    assert camera.find('.//horizontal_fov').text == '1.2'
    assert camera.find('.//width').text == '1280'
    assert camera.find('.//height').text == '960'


def test_table_can_not_stop_the_arm(tmp_path):
    world = make_world(tmp_path)

    assert not world.findall('include')
    assert not world.findall('.//collision')
