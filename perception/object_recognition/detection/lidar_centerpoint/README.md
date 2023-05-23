# Progress
* Cmake and package file for ROS-1
* Replace ROS-2 launch file with ROS-1 launch file
* Replace part of C++14/17 APIs to C++11
* Replace ROS-2 msgs with ROS-1 msgs
* Replace ROS-2 APIs in src/node.cpp
* Replace part of rclcpp APIs to roscpp APIs
* update docker-hub image: loopxai/autoware-archi:latest-melodic-base-cuda

# To-do
* Replace all ROS-2 API with ROS-1 API
* How to safely multi-thread using ROS-1 APIs, which is lacking
* Update all docker images are not updated with libtorch

# Links that may help
* https://docs.ros.org/en/foxy/Contributing/Migration-Guide.html
* http://design.ros2.org/articles/ament.html
* http://design.ros2.org/articles/changes.html

# Install libTorch(C++-only) on x86 ubuntu
```
wget https://download.pytorch.org/libtorch/cu102/libtorch-cxx11-abi-shared-with-deps-1.10.0%2Bcu102.zip
unzip libtorch-*.zip
sudo cp -r libtorch /usr/local/
```
* Alternatively you can use this docker image: loopxai/autoware-archi:latest-melodic-base-cuda
* Note: Other docker images are not updated with libtorch
# Install libTorch(C++-only) on Xavier
The only option is to build from source. This will take 6 -8 hours.
Tutorial can be found on:
* https://forums.developer.nvidia.com/t/pytorch-for-jetson-version-1-10-now-available/72048
* https://github.com/pytorch/pytorch/blob/master/docs/libtorch.rst
* Alternatively download my prebuild lib (Jetpack 4.5.1 rev1) from link below:

# CenterPoint TensorRT

This is a 3D object detection implementation of CenterPoint supporting TensorRT inference.

The models are trained with [OpenPCDet](https://github.com/tier4/OpenPCDet)

The object.existence_probability is stored the value of classification confidence of DNN, not probability.

## Parameters

### Input Topics

| Name             | Type        | Description                          |
| ---------------- | ----------- | ------------------------------------ |
| input/pointcloud | PointCloud2 | Point Clouds (x, y, z and intensity) |

### Output Topics

| Name                           | Type                          | Description            |
| ------------------------------ | ----------------------------- | ---------------------- |
| output/objects                 | DynamicObjectWithFeatureArray | 3D Bounding Box        |
| debug/pointcloud_densification | PointCloud2                   | multi-frame pointcloud |

### ROS Parameters

| Name                      | Type   | Description                                                 | Default |
| ------------------------- | ------ | ----------------------------------------------------------- | ------- |
| score_threshold           | float  | detected objects with score less than threshold are ignored | `0.4`   |
| densification_base_frame  | string | the base frame id to fuse multi-frame pointcloud            | `map`   |
| densification_past_frames | int    | the number of past frames to fuse with the current frame    | `1`     |
| use_cuda_preprocessor     | bool   | transform pointcloud to voxel-format on GPU                 | `false` |
| use_vfe_trt               | bool   | use TensorRT VoxelFeatureEncoder                            | `false` |
| use_head_trt              | bool   | use TensorRT DetectionHead                                  | `true`  |
| trt_precision             | string | TensorRT inference precision: `fp32` or `fp16`              | `fp16`  |
| vfe_onnx_path             | string | path to VoxelFeatureEncoder ONNX file                       |         |
| vfe_engine_path           | string | path to VoxelFeatureEncoder TensorRT Engine file            |         |
| vfe_pt_path               | string | path to VoxelFeatureEncoder TorchScript file                |         |
| head_onnx_path            | string | path to DetectionHead ONNX file                             |         |
| head_engine_path          | string | path to DetectionHead TensorRT Engine file                  |         |
| head_pt_path              | string | path to DetectionHead TorchScript file                      |         |

## For Developers

If you have an error like `'GOMP_4.5' not found`, replace the OpenMP library in libtorch.

```bash
sudo apt install libgomp1 -y
rm /path/to/libtorch/lib/libgomp-75eea7e8.so.1
ln -s /usr/lib/x86_64-linux-gnu/libgomp.so.1 /path/to/libtorch/lib/libgomp-75eea7e8.so.1
```

## Reference

Yin, Tianwei, Xingyi Zhou, and Philipp Krähenbühl. "Center-based 3d object detection and tracking." arXiv preprint arXiv:2006.11275 (2020).

## Reference Repositories

- <https://github.com/tianweiy/CenterPoint>
- <https://github.com/open-mmlab/OpenPCDet>
- <https://github.com/poodarchu/Det3D>
- <https://github.com/xingyizhou/CenterNet>
- <https://github.com/lzccccc/SMOKE>
- <https://github.com/yukkysaito/autoware_perception>
- <https://github.com/pytorch/pytorch>
