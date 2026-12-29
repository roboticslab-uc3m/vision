| Group | Parameter           | Type   | Units | Default Value              | Required | Description                       | Notes                 |
|:-----:|:-------------------:|:------:|:-----:|:--------------------------:|:--------:|:---------------------------------:|:---------------------:|
|       | trainedModel        | string |       | yolo/yolov8n.onnx          | yes      | trained model file                |                       |
|       | configDNNModel      | string |       |                            | no       | configuration file                | legacy, used for darknet                      |
|       | framework           | string |       | onnx                       | no       | framework                         | onnx                      |
|       | classesTrainedModel | string |       | coco-object-categories.txt | no       | file with trained classes         |                       |
|       | backend             | string |       | default                    | no       | backend                           | default, opencv, cuda |
|       | target              | string |       | cpu                        | no       | target device                     | cpu, opencl, cuda     |
|       | scale               | float  |       | 0.00392                    | no       | scale                             |                       |
|       | mean                | double |       | 0.0                        | no       | mean                              |                       |
|       | confThreshold       | float  |       | 0.1                        | no       | confidence threshold              |                       |
|       | nmsThreshold        | float  |       | 0.4                        | no       | non maximum suppression threshold |                       |
