#!/usr/bin/env python3

import yarp
import roboticslab_vision

detectorOptions = yarp.Property()
detectorOptions.put("device", "ArucoDetector")
detectorDevice = yarp.PolyDriver(detectorOptions)

if not detectorDevice.isValid():
    print("Device not available")
    raise SystemExit

iDetector = roboticslab_vision.viewIDetector(detectorDevice)

rf = yarp.ResourceFinder()
rf.setDefaultContext("ArucoDetector")
arucoFullName = rf.findFileByName("tests/aruco.png")
yarpImgRgb = yarp.ImageRgb()

if not yarp.read(yarpImgRgb, arucoFullName, yarp.FORMAT_PNG):
    print("Image file not available")
    raise SystemExit

print("detect()")
detectedObjects = yarp.Bottle()

if not iDetector.detect(yarpImgRgb, detectedObjects):
    print("Detector failed")
    raise SystemExit

for i in range(detectedObjects.size()):
    tlX = detectedObjects.get(i).asList().find("tlx").asInt32()
    tlY = detectedObjects.get(i).asList().find("tly").asInt32()
    trX = detectedObjects.get(i).asList().find("trx").asInt32()
    trY = detectedObjects.get(i).asList().find("try").asInt32()
    brX = detectedObjects.get(i).asList().find("brx").asInt32()
    brY = detectedObjects.get(i).asList().find("bry").asInt32()
    blX = detectedObjects.get(i).asList().find("blx").asInt32()
    blY = detectedObjects.get(i).asList().find("bly").asInt32()
    id = detectedObjects.get(i).asList().find("id").asInt32()

    print("aruco%d [[%d,%d],[%d,%d],[%d,%d],[%d,%d]]: \"%d\"" % (i, tlX, tlY, trX, trY, brX, brY, blX, blY, id))
