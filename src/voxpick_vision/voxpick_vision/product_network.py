"""
Finds products in pictures with the trained network, as a helper of product_detector.

PyTorch needs a newer NumPy than ROS, so this runs in the training environment (.venv) as
its own process. It reads "width height" and then the BGR pixels from stdin, and answers with
one line of JSON per picture: [[name, confidence, [[x, y], ...4 corners]], ...]
"""
import json
import os
import sys

import numpy as np

MIN_CONFIDENCE = 0.6


def main():
    answers = os.fdopen(os.dup(1), 'w')
    os.dup2(2, 1)  # anything a library prints must not end up between the answers

    import torch
    from ultralytics import YOLO
    torch.set_num_threads(4)  # leave the rest of the processor to Gazebo and MoveIt
    network = YOLO(sys.argv[1])

    pictures = sys.stdin.buffer
    while header := pictures.readline():
        width, height = map(int, header.split())
        picture = np.frombuffer(pictures.read(width * height * 3), np.uint8)
        found = network.predict(picture.reshape(height, width, 3), imgsz=640,
                                conf=MIN_CONFIDENCE, device='cpu', verbose=False)[0].obb
        answers.write(json.dumps([
            [network.names[int(number)], float(confidence), corners.tolist()]
            for number, confidence, corners in zip(found.cls, found.conf, found.xyxyxyxy)
        ]) + '\n')
        answers.flush()


if __name__ == '__main__':
    main()
