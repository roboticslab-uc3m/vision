#!/usr/bin/env python3

import yarp
import roboticslab_vision

detectorOptions = yarp.Property()
detectorOptions.put("device", "DnnDetector")
detectorOptions.put("trainedModel", "yolo/yolov8n.onnx")
detectorOptions.put("configDNNModel", "")
detectorOptions.put("classesTrainedModel", "coco-object-categories.txt")
detectorOptions.put("framework", "onnx")
detectorOptions.put("backend", "default")
detectorOptions.put("target", "cpu")

detectorDevice = yarp.PolyDriver(detectorOptions)

if not detectorDevice.isValid():
    print("Device not available")
    raise SystemExit

iDetector = roboticslab_vision.viewIDetector(detectorDevice)

rf = yarp.ResourceFinder()
rf.setDefaultContext("DnnDetector")
sampleFullName = rf.findFileByName("tests/teddy-bear.ppm")
yarpImgRgb = yarp.ImageRgb()

if not yarp.read(yarpImgRgb, sampleFullName, yarp.FORMAT_PPM):
    print("Image file not available")
    raise SystemExit

print("detect()")
detectedObjects = yarp.Bottle()

if not iDetector.detect(yarpImgRgb, detectedObjects):
    print("Detector failed")
    raise SystemExit

detectedObject = detectedObjects.get(0).asList()

print("tlx: %d" % detectedObject.find("tlx").asInt32()) # 71
print("tly: %d" % detectedObject.find("tly").asInt32()) # 30
print("brx: %d" % detectedObject.find("brx").asInt32()) # 304
print("bry: %d" % detectedObject.find("bry").asInt32()) # 252

print("confidence: %f" % detectedObject.find("confidence").asFloat64()) # 0.873415
print("category: %s" % detectedObject.find("category").asString()) # teddy bear <3
