// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include <cctype>

#include <algorithm>
#include <fstream>

#include <yarp/os/LogComponent.h>
#include <yarp/os/LogStream.h>
#include <yarp/os/Property.h>
#include <yarp/os/ResourceFinder.h>

#include <yarp/cv/Cv.h>

#include "DnnDetector.hpp"

using namespace roboticslab;

namespace
{
    YARP_LOG_COMPONENT(DNN, "rl.DnnDetector")
}

bool DnnDetector::open(yarp::os::Searchable & config)
{
    if (!parseParams(config))
    {
        yCError(DNN) << "Failed to parse parameters";
        return false;
    }

    cv::dnn::Backend backend;

    if (m_backend == "default")
    {
        backend = cv::dnn::Backend::DNN_BACKEND_DEFAULT;
    }
    else if (m_backend == "openvino")
    {
        backend = cv::dnn::DNN_BACKEND_INFERENCE_ENGINE;
    }
    else if (m_backend == "opencv")
    {
        backend = cv::dnn::DNN_BACKEND_OPENCV;
    }
    else if (m_backend == "vkcom")
    {
        backend = cv::dnn::DNN_BACKEND_VKCOM;
    }
    else if (m_backend == "cuda")
    {
        backend = cv::dnn::DNN_BACKEND_CUDA;
    }
    else if (m_backend == "webnn")
    {
        backend = cv::dnn::DNN_BACKEND_WEBNN;
    }
    else if (m_backend == "cann")
    {
        backend = cv::dnn::DNN_BACKEND_CANN;
    }
    else
    {
        yCError(DNN) << "Unknown backend:" << m_backend;
        return false;
    }

    cv::dnn::Target target;

    if (m_target == "cpu")
    {
        target = cv::dnn::DNN_TARGET_CPU;
    }
    else if (m_target == "opencl")
    {
        target = cv::dnn::DNN_TARGET_OPENCL;
    }
    else if (m_target == "opencl_fp16")
    {
        target = cv::dnn::DNN_TARGET_OPENCL_FP16;
    }
    else if (m_target == "myriad")
    {
        target = cv::dnn::DNN_TARGET_MYRIAD;
    }
    else if (m_target == "vulkan")
    {
        target = cv::dnn::DNN_TARGET_VULKAN;
    }
    else if (m_target == "fpga")
    {
        target = cv::dnn::DNN_TARGET_FPGA;
    }
    else if (m_target == "cuda")
    {
        target = cv::dnn::DNN_TARGET_CUDA;
    }
    else if (m_target == "cuda_fp16")
    {
        target = cv::dnn::DNN_TARGET_CUDA_FP16;
    }
    else if (m_target == "hddl")
    {
        target = cv::dnn::DNN_TARGET_HDDL;
    }
    else if (m_target == "npu")
    {
        target = cv::dnn::DNN_TARGET_NPU;
    }
    else if (m_target == "cpu_fp16")
    {
        target = cv::dnn::DNN_TARGET_CPU_FP16;
    }
    else
    {
        yCError(DNN) << "Unknown target:" << m_target;
        return false;
    }

    yarp::os::ResourceFinder rf;
    rf.setDefaultContext("DnnDetector");

    std::string modelPath = rf.findFileByName(m_trainedModel);
    std::string configDNNPath = rf.findFileByName(m_configDNNModel);
    std::string classesPath = rf.findFileByName(m_classesTrainedModel);

    if (modelPath.empty())
    {
        yCError(DNN) << "No model file!";
        return false;
    }

    std::ifstream ifs(classesPath.c_str());

    if (!ifs.is_open())
    {
        yCError(DNN) << "Classes file" << classesPath << "not found";
        return false;
    }

    std::string line;

    while (std::getline(ifs, line))
    {
        classes.push_back(std::move(line));
    }

    try
    {
        net = cv::dnn::readNet(modelPath, configDNNPath, m_framework);
    }
    catch (const cv::Exception & ex)
    {
        yCError(DNN) << "Failed to load DNN model:" << ex.what();
        return false;
    }

    net.setPreferableBackend(backend);
    net.setPreferableTarget(target);
    outNames = net.getUnconnectedOutLayersNames();

    mean = {m_mean, m_mean, m_mean};

    usingOnnxModel =
        m_framework == "onnx" ||
        modelPath.size() >= 5 &&
        modelPath.compare(modelPath.size() - 5, 5, ".onnx") == 0;

    return true;
}

/*****************************************************************/

yarp::dev::ReturnValue DnnDetector::detect(const yarp::sig::Image & inYarpImg, yarp::os::Bottle & detectedObjects)
{
    yarp::sig::ImageOf<yarp::sig::PixelBgr> inYarpImgBgr;
    inYarpImgBgr.copy(inYarpImg);
    cv::Mat inCvMat = yarp::cv::toCvMat(inYarpImgBgr);

    // adapted from https://docs.opencv.org/4.3.0/d4/db9/samples_2dnn_2object_detection_8cpp-example.html

    preprocess(inCvMat);

    std::vector<cv::Mat> outs;
    net.forward(outs, outNames);

    postprocess(inCvMat.size(), outs, detectedObjects);

    return yarp::dev::ReturnValue_ok;
}

/************************************************************************/

void DnnDetector::preprocess(const cv::Mat & frame)
{
    cv::Mat blob;

    if (usingOnnxModel)
    {
        constexpr int inputSize = 640;

        letterboxScale = std::min(static_cast<float>(inputSize) / frame.cols,
                                  static_cast<float>(inputSize) / frame.rows);

        cv::Mat resized;

        cv::Size resizedSize(cvRound(frame.cols * letterboxScale),
                             cvRound(frame.rows * letterboxScale));

        cv::resize(frame, resized, resizedSize);

        cv::Mat letterboxed(inputSize, inputSize, CV_8UC3, cv::Scalar(114, 114, 114));
        letterboxPadX = (inputSize - resized.cols) / 2;
        letterboxPadY = (inputSize - resized.rows) / 2;

        resized.copyTo(letterboxed(cv::Rect(letterboxPadX, letterboxPadY, resized.cols, resized.rows)));

        cv::dnn::blobFromImage(letterboxed, blob, m_scale, cv::Size(inputSize, inputSize),
                               mean, true, false, CV_32F);

        net.setInput(blob, "", 1.0, cv::Scalar());
    }
    else
    {
        cv::dnn::blobFromImage(frame, blob, 1.0, frame.size(), cv::Scalar(), true, false, CV_8U);
        net.setInput(blob, "", m_scale, mean);
    }

    if (!usingOnnxModel && net.getLayer(0)->outputNameToIndex("im_info") != -1) // Faster-RCNN or R-FCN
    {
        cv::Mat imInfo(1, 3, CV_32F);
        imInfo.at<float>(0, 0) = static_cast<float>(frame.rows);
        imInfo.at<float>(0, 1) = static_cast<float>(frame.cols);
        imInfo.at<float>(0, 2) = 1.6f;
        net.setInput(imInfo, "im_info");
    }
}

/************************************************************************/

void DnnDetector::postprocess(const cv::Size & size, const std::vector<cv::Mat> & outs, yarp::os::Bottle & detectedObjects)
{
    std::string outLayerType;

    if (!usingOnnxModel)
    {
        std::vector<int> outLayers = net.getUnconnectedOutLayers();

        if (outLayers.empty())
        {
            yCWarning(DNN) << "Network has no unconnected output layers";
            return;
        }

        outLayerType = net.getLayer(outLayers[0])->type;
    }

    std::vector<int> classIds;
    std::vector<float> confidences;
    std::vector<cv::Rect> boxes;

    if (usingOnnxModel)
    {
        const int classCount = static_cast<int>(classes.size());

        for (const cv::Mat & out : outs)
        {
            const auto * data = reinterpret_cast<const float *>(out.ptr<float>());

            int rowCount = 0;
            int columnCount = 0;
            bool rowMajor = true;

            if (out.dims == 2)
            {
                if (out.cols == classCount + 4 || out.cols == classCount + 5)
                {
                    rowCount = out.rows;
                    columnCount = out.cols;
                }
                else if (out.rows == classCount + 4 || out.rows == classCount + 5)
                {
                    rowCount = out.cols;
                    columnCount = out.rows;
                    rowMajor = false;
                }
            }
            else if (out.dims == 3)
            {
                const int dim0 = out.size[0];
                const int dim1 = out.size[1];
                const int dim2 = out.size[2];

                if (dim0 != 1)
                {
                    continue;
                }

                if (dim2 == classCount + 4 || dim2 == classCount + 5)
                {
                    rowCount = dim1;
                    columnCount = dim2;
                }
                else if (dim1 == classCount + 4 || dim1 == classCount + 5)
                {
                    rowCount = dim2;
                    columnCount = dim1;
                    rowMajor = false;
                }
            }

            if (rowCount <= 0 || columnCount <= 0)
            {
                yCWarning(DNN) << "Unsupported ONNX output shape:"
                               << "dims=" << out.dims
                               << "rows=" << out.rows
                               << "cols=" << out.cols;
                continue;
            }

            for (int i = 0; i < rowCount; ++i)
            {
                const float * row = rowMajor ? data + i * columnCount : nullptr;

                float cx;
                float cy;
                float width;
                float height;
                float objectness = 1.0f;
                int classId = 0;
                float confidence = 0.0f;

                if (rowMajor)
                {
                    cx = row[0];
                    cy = row[1];
                    width = row[2];
                    height = row[3];

                    if (columnCount == classCount + 5)
                    {
                        objectness = row[4];

                        for (int c = 0; c < columnCount - 5; ++c)
                        {
                            if (row[5 + c] * objectness > confidence)
                            {
                                confidence = row[5 + c] * objectness;
                                classId = c;
                            }
                        }
                    }
                    else
                    {
                        for (int c = 0; c < columnCount - 4; ++c)
                        {
                            if (row[4 + c] > confidence)
                            {
                                confidence = row[4 + c];
                                classId = c;
                            }
                        }
                    }
                }
                else
                {
                    cx = data[i];
                    cy = data[rowCount + i];
                    width = data[rowCount * 2 + i];
                    height = data[rowCount * 3 + i];

                    if (columnCount == classCount + 5)
                    {
                        objectness = data[rowCount * 4 + i];

                        for (int c = 0; c < classCount; ++c)
                        {
                            const float candidate =
                                data[rowCount * (5 + c) + i] * objectness;

                            if (candidate > confidence)
                            {
                                confidence = candidate;
                                classId = c;
                            }
                        }
                    }
                    else
                    {
                        for (int c = 0; c < classCount; ++c)
                        {
                            if (data[rowCount * (4 + c) + i] > confidence)
                            {
                                confidence = data[rowCount * (4 + c) + i];
                                classId = c;
                            }
                        }
                    }
                }

                if (confidence <= m_confThreshold)
                {
                    continue;
                }

                const float centerX = (cx - letterboxPadX) / letterboxScale;
                const float centerY = (cy - letterboxPadY) / letterboxScale;
                const float boxWidth = width / letterboxScale;
                const float boxHeight = height / letterboxScale;

                int left = cvRound(centerX - boxWidth * 0.5f);
                int top = cvRound(centerY - boxHeight * 0.5f);
                int boxW = cvRound(boxWidth);
                int boxH = cvRound(boxHeight);

                left = std::max(0, left);
                top = std::max(0, top);
                boxW = std::min(boxW, size.width - left);
                boxH = std::min(boxH, size.height - top);

                if (boxW <= 0 || boxH <= 0)
                {
                    continue;
                }

                classIds.push_back(classId);
                confidences.push_back(confidence);
                boxes.emplace_back(left, top, boxW, boxH);
            }
        }
    }
    else if (outLayerType == "DetectionOutput")
    {
        // Network produces output blob with a shape 1x1xNx7 where N is a number of
        // detections and an every detection is a vector of values
        // [batchId, classId, confidence, left, top, right, bottom]

        for (const auto & out : outs)
        {
            float *data = (float *)out.data;

            for (std::size_t i = 0; i < out.total(); i += 7)
            {
                float confidence = data[i + 2];

                if (confidence > m_confThreshold)
                {
                    int left = (int)data[i + 3];
                    int top = (int)data[i + 4];
                    int right = (int)data[i + 5];
                    int bottom = (int)data[i + 6];
                    int width = right - left + 1;
                    int height = bottom - top + 1;

                    if (width <= 2 || height <= 2)
                    {
                        left = (int)(data[i + 3] * size.width);
                        top = (int)(data[i + 4] * size.height);
                        right = (int)(data[i + 5] * size.width);
                        bottom = (int)(data[i + 6] * size.height);
                        width = right - left + 1;
                        height = bottom - top + 1;
                    }

                    classIds.push_back((int)(data[i + 1]) - 1); // Skip 0th background class id.
                    confidences.push_back(confidence);
                    boxes.emplace_back(left, top, width, height);
                }
            }
        }
    }
    else if (outLayerType == "Region")
    {
        // Network produces output blob with a shape NxC where N is a number of
        // detected objects and C is a number of classes + 4 where the first 4
        // numbers are [center_x, center_y, width, height]

        for (const auto & out : outs)
        {
            float *data = (float *)out.data;

            for (int i = 0; i < out.rows; ++i, data += out.cols)
            {
                cv::Mat scores = out.row(i).colRange(5, out.cols);
                cv::Point classIdPoint;
                double confidence;
                cv::minMaxLoc(scores, 0, &confidence, 0, &classIdPoint);

                if (confidence > m_confThreshold)
                {
                    int centerX = (int)(data[0] * size.width);
                    int centerY = (int)(data[1] * size.height);
                    int width = (int)(data[2] * size.width);
                    int height = (int)(data[3] * size.height);
                    int left = centerX - width / 2;
                    int top = centerY - height / 2;

                    classIds.push_back(classIdPoint.x);
                    confidences.push_back((float)confidence);
                    boxes.emplace_back(left, top, width, height);
                }
            }
        }
    }
    else
    {
        yCWarning(DNN) << "Unknown layer type:" << outLayerType;
        return;
    }

    std::vector<int> indices;
    cv::dnn::NMSBoxes(boxes, confidences, m_confThreshold, m_nmsThreshold, indices);

    for (auto idx : indices)
    {
        if (idx < 0 ||
            idx >= static_cast<int>(boxes.size()) ||
            idx >= static_cast<int>(classIds.size()) ||
            idx >= static_cast<int>(confidences.size()) ||
            classIds[idx] < 0 ||
            classIds[idx] >= static_cast<int>(classes.size()))
        {
            continue;
        }

        const cv::Rect & box = boxes[idx];
        float confidence = confidences[idx];
        const std::string className = classes[classIds[idx]];

        yarp::os::Property dict = {
            {"category", yarp::os::Value(className)},
            {"confidence", yarp::os::Value(confidence)},
            {"tlx", yarp::os::Value(box.x)},
            {"tly", yarp::os::Value(box.y)},
            {"brx", yarp::os::Value(box.x + box.width)},
            {"bry", yarp::os::Value(box.y + box.height)}
        };

        yCInfo(DNN) << "Detected" << className << "with" << confidence << "confidence";
        detectedObjects.addList().fromString(dict.toString());
    }
}

/************************************************************************/
