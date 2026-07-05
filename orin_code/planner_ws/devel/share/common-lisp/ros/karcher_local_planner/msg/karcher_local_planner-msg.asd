
(cl:in-package :asdf)

(defsystem "karcher_local_planner-msg"
  :depends-on (:roslisp-msg-protocol :roslisp-utils )
  :components ((:file "_package")
    (:file "Waypoint" :depends-on ("_package_Waypoint"))
    (:file "_package_Waypoint" :depends-on ("_package"))
    (:file "WaypointArray" :depends-on ("_package_WaypointArray"))
    (:file "_package_WaypointArray" :depends-on ("_package"))
  ))