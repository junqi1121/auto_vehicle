;; Auto-generated. Do not edit!


(when (boundp 'karcher_local_planner::WaypointArray)
  (if (not (find-package "KARCHER_LOCAL_PLANNER"))
    (make-package "KARCHER_LOCAL_PLANNER"))
  (shadow 'WaypointArray (find-package "KARCHER_LOCAL_PLANNER")))
(unless (find-package "KARCHER_LOCAL_PLANNER::WAYPOINTARRAY")
  (make-package "KARCHER_LOCAL_PLANNER::WAYPOINTARRAY"))

(in-package "ROS")
;;//! \htmlinclude WaypointArray.msg.html


(defclass karcher_local_planner::WaypointArray
  :super ros::object
  :slots (_waypoints ))

(defmethod karcher_local_planner::WaypointArray
  (:init
   (&key
    ((:waypoints __waypoints) ())
    )
   (send-super :init)
   (setq _waypoints __waypoints)
   self)
  (:waypoints
   (&rest __waypoints)
   (if (keywordp (car __waypoints))
       (send* _waypoints __waypoints)
     (progn
       (if __waypoints (setq _waypoints (car __waypoints)))
       _waypoints)))
  (:serialization-length
   ()
   (+
    ;; karcher_local_planner/Waypoint[] _waypoints
    (apply #'+ (send-all _waypoints :serialization-length)) 4
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; karcher_local_planner/Waypoint[] _waypoints
     (write-long (length _waypoints) s)
     (dolist (elem _waypoints)
       (send elem :serialize s)
       )
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; karcher_local_planner/Waypoint[] _waypoints
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _waypoints (let (r) (dotimes (i n) (push (instance karcher_local_planner::Waypoint :init) r)) r))
     (dolist (elem- _waypoints)
     (send elem- :deserialize buf ptr-) (incf ptr- (send elem- :serialization-length))
     ))
   ;;
   self)
  )

(setf (get karcher_local_planner::WaypointArray :md5sum-) "ec69749e11c3dcc3a859fe48ca80be6e")
(setf (get karcher_local_planner::WaypointArray :datatype-) "karcher_local_planner/WaypointArray")
(setf (get karcher_local_planner::WaypointArray :definition-)
      "Waypoint[] waypoints
================================================================================
MSG: karcher_local_planner/Waypoint
float64 x
float64 y
float64 heading
float64 left_width
float64 right_width
float64 speed
int8 id
")



(provide :karcher_local_planner/WaypointArray "ec69749e11c3dcc3a859fe48ca80be6e")


