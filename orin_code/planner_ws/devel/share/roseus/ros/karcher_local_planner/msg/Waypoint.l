;; Auto-generated. Do not edit!


(when (boundp 'karcher_local_planner::Waypoint)
  (if (not (find-package "KARCHER_LOCAL_PLANNER"))
    (make-package "KARCHER_LOCAL_PLANNER"))
  (shadow 'Waypoint (find-package "KARCHER_LOCAL_PLANNER")))
(unless (find-package "KARCHER_LOCAL_PLANNER::WAYPOINT")
  (make-package "KARCHER_LOCAL_PLANNER::WAYPOINT"))

(in-package "ROS")
;;//! \htmlinclude Waypoint.msg.html


(defclass karcher_local_planner::Waypoint
  :super ros::object
  :slots (_x _y _heading _left_width _right_width _speed _id ))

(defmethod karcher_local_planner::Waypoint
  (:init
   (&key
    ((:x __x) 0.0)
    ((:y __y) 0.0)
    ((:heading __heading) 0.0)
    ((:left_width __left_width) 0.0)
    ((:right_width __right_width) 0.0)
    ((:speed __speed) 0.0)
    ((:id __id) 0)
    )
   (send-super :init)
   (setq _x (float __x))
   (setq _y (float __y))
   (setq _heading (float __heading))
   (setq _left_width (float __left_width))
   (setq _right_width (float __right_width))
   (setq _speed (float __speed))
   (setq _id (round __id))
   self)
  (:x
   (&optional __x)
   (if __x (setq _x __x)) _x)
  (:y
   (&optional __y)
   (if __y (setq _y __y)) _y)
  (:heading
   (&optional __heading)
   (if __heading (setq _heading __heading)) _heading)
  (:left_width
   (&optional __left_width)
   (if __left_width (setq _left_width __left_width)) _left_width)
  (:right_width
   (&optional __right_width)
   (if __right_width (setq _right_width __right_width)) _right_width)
  (:speed
   (&optional __speed)
   (if __speed (setq _speed __speed)) _speed)
  (:id
   (&optional __id)
   (if __id (setq _id __id)) _id)
  (:serialization-length
   ()
   (+
    ;; float64 _x
    8
    ;; float64 _y
    8
    ;; float64 _heading
    8
    ;; float64 _left_width
    8
    ;; float64 _right_width
    8
    ;; float64 _speed
    8
    ;; int8 _id
    1
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; float64 _x
       (sys::poke _x (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
     ;; float64 _y
       (sys::poke _y (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
     ;; float64 _heading
       (sys::poke _heading (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
     ;; float64 _left_width
       (sys::poke _left_width (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
     ;; float64 _right_width
       (sys::poke _right_width (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
     ;; float64 _speed
       (sys::poke _speed (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
     ;; int8 _id
       (write-byte _id s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; float64 _x
     (setq _x (sys::peek buf ptr- :double)) (incf ptr- 8)
   ;; float64 _y
     (setq _y (sys::peek buf ptr- :double)) (incf ptr- 8)
   ;; float64 _heading
     (setq _heading (sys::peek buf ptr- :double)) (incf ptr- 8)
   ;; float64 _left_width
     (setq _left_width (sys::peek buf ptr- :double)) (incf ptr- 8)
   ;; float64 _right_width
     (setq _right_width (sys::peek buf ptr- :double)) (incf ptr- 8)
   ;; float64 _speed
     (setq _speed (sys::peek buf ptr- :double)) (incf ptr- 8)
   ;; int8 _id
     (setq _id (sys::peek buf ptr- :char)) (incf ptr- 1)
     (if (> _id 127) (setq _id (- _id 256)))
   ;;
   self)
  )

(setf (get karcher_local_planner::Waypoint :md5sum-) "73f08858efeda0bc8be467d3e3f76dcf")
(setf (get karcher_local_planner::Waypoint :datatype-) "karcher_local_planner/Waypoint")
(setf (get karcher_local_planner::Waypoint :definition-)
      "float64 x
float64 y
float64 heading
float64 left_width
float64 right_width
float64 speed
int8 id
")



(provide :karcher_local_planner/Waypoint "73f08858efeda0bc8be467d3e3f76dcf")


