#!/usr/bin/env python3
# /home/lyh/anaconda3/envs/pytorch1.6/bin/python3.8
import torch
import os
import cv2

model = torch.hub.load('../yolov5', 'custom', path='../weights/best.pt', source='local')
imgs = ['../datasets/images/IMG_20250802_164117.jpg']
results = model(imgs)
# results.print()
results.show()

print(results.xyxy[0])



