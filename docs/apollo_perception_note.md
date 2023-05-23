2021.11.07:

## Using  Apollo LiDAR-based perception packages

pipeline: 

​	<span style="color:red">/points_raw</span> ==>

​	1. <span style="color:blue">/perception/object_recognition/detection/lidar_apollo_instance_segmentation</span> ==>

​	<span style="color:red">/perception/object_recognition/detection/labeled_cluster</span> ==>

​	2. <span style="color:blue">/perception/object_recognition/detection/shape_estimation</span> ==>

​	<span style="color:red">/perception/object_recognition/detection/object</span> ==>

 3. <span style="color:blue">/perception/object_recognition/tracking/multi_object_tracker</span> ==>

    <span style="color:red">/perception/object_recognition/tracking/objects</span> ==>

 4. <span style="color:blue">/perception/object_recognition/prediction/map_based_prediction</span> ==> 

    <span style="color:red">/perception/object_recognition/objects</span>

Issues:

1.  It ends at step 2.
2. map_based prediction's: subscribe map/vector_map --> /vector_map
3. fix /map/map/vector_map

