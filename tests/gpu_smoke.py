"""Run inside the built container after colcon build. Does not start ROS nodes."""
import importlib
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

import numpy as np
import torch
import torchvision
import tensorrt as trt
from ultralytics import YOLO
from cv_bridge import CvBridge
from ament_index_python.packages import get_package_prefix
from ros2_pydata import image_to_np, to_detection2d_array, from_detection2d_array, to_label_info, from_label_info
from pilotnet.trt_engine_loader import TensorRTModel
from yolo_vision.utils import parse_predictions

# Exercise CUDA and torchvision's compiled GPU operators.
assert torch.cuda.is_available()
x = torch.arange(256, dtype=torch.float32, device='cuda').reshape(16, 16)
torch.testing.assert_close(x @ torch.eye(16, device='cuda'), x)
boxes = torch.tensor([[0., 0., 10., 10.], [1., 1., 9., 9.]], device='cuda')
scores = torch.tensor([0.9, 0.8], device='cuda')
assert torchvision.ops.nms(boxes, scores, 0.5).tolist() == [0]
torch.cuda.synchronize()
print('PyTorch and torchvision CUDA passed:', torch.cuda.get_device_name(0))

# Build a fresh TensorRT engine on this GPU, then exercise PilotNet's PyCUDA path.
logger = trt.Logger(trt.Logger.WARNING)
builder = trt.Builder(logger)
network = builder.create_network(0)
input_tensor = network.add_input('input', trt.float32, (1, 35, 160, 1))
scale = network.add_constant((1, 1, 1, 1), np.array([2.], dtype=np.float32))
output = network.add_elementwise(input_tensor, scale.get_output(0), trt.ElementWiseOperation.PROD).get_output(0)
output.name = 'output'
network.mark_output(output)
config = builder.create_builder_config()
config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, 64 * 1024 * 1024)
serialized = builder.build_serialized_network(network, config)
assert serialized is not None
with TemporaryDirectory() as directory:
    engine_path = Path(directory) / 'double.engine'
    engine_path.write_bytes(bytes(serialized))
    model = TensorRTModel(str(engine_path))
    image = np.arange(35 * 160, dtype=np.float32).reshape(35, 160, 1) / 1000
    np.testing.assert_allclose(model.predict(image), image.ravel() * 2, rtol=1e-5)
print('TensorRT engine build and PilotNet/PyCUDA inference passed:', trt.__version__)

# Run the bundled YOLO checkpoint on CUDA without downloading weights.
yolo = YOLO('/opt/models/yolo11n.pt')
result = yolo.predict(np.zeros((64, 64, 3), dtype=np.uint8), device=0, imgsz=64, verbose=False)
assert len(result) == 1
assert next(yolo.predictor.model.model.parameters()).is_cuda
assert result[0].boxes.data.is_cuda
print('Ultralytics CUDA inference passed')

# Check Jazzy message conversion and the class-ID/score order used by YOLO.
labels = {0: 'vehicle', 1: 'stop_sign'}
assert from_label_info(to_label_info(labels)) == labels
boxes = SimpleNamespace(conf=torch.tensor([0.9]), cls=torch.tensor([1.]), xywh=torch.tensor([[10., 20., 30., 40.]]))
success, detections = parse_predictions([SimpleNamespace(boxes=boxes)])
assert success
message = to_detection2d_array(detections, 123.0)
detection = from_detection2d_array(message, 7)[0]
assert detection.label == '1' and abs(detection.score - 0.9) < 1e-5
assert detection.seq == 7 and detection.height == 40.
image = np.arange(36, dtype=np.uint8).reshape(3, 4, 3)
image_message = CvBridge().cv2_to_imgmsg(image, encoding='bgr8')
np.testing.assert_array_equal(image_to_np(image_message)[0], image)

# Import application modules without constructing nodes or publishing commands.
for module in ['drive_manager.drive_manager_node', 'pilotnet.run_pilotnet', 'yolo_vision.run_yolo', 'vision_speed_guard.speed_guard_node']:
    importlib.import_module(module)
# Check the interpreter used by ros2 run, without constructing a vehicle node.
entrypoint = Path(get_package_prefix('pilotnet')) / 'lib/pilotnet/run_pilotnet'
node_python = entrypoint.read_text().splitlines()[0].removeprefix('#!')
subprocess.run([node_python, '-c', 'import pilotnet.run_pilotnet; import yolo_vision.run_yolo'], check=True)
print('ROS Jazzy application imports, entrypoint interpreter and message conversion passed')
