#include <webots/robot.h>
#include <webots/receiver.h>
#include <webots/supervisor.h>
#include <stdio.h>

int main(int argc, char **argv) {
  wb_robot_init();
  int timestep = (int)wb_robot_get_basic_time_step();

  // Get the receiver
  WbDeviceTag receiver = wb_robot_get_device("paint_receiver");
  wb_receiver_enable(receiver, timestep);

  // Get the root node of the world to add paint splats to
  WbNodeRef root_node = wb_supervisor_node_get_root();
  WbFieldRef root_children_field = wb_supervisor_node_get_field(root_node, "children");

  while (wb_robot_step(timestep) != -1) {
    // Check if a message (coordinates) has been received
    if (wb_receiver_get_queue_length(receiver) > 0) {
      const double *hit_point = (const double *)wb_receiver_get_data(receiver);
      
      // Prepare the string that defines our paint splat object
      char splat_string[256];
      sprintf(splat_string,
        "Shape { "
          "translation %f %f %f "
          "geometry Cylinder { radius 0.05 height 0.001 } "
          "appearance PBRAppearance { baseColor 1 0 0 roughness 1 } "
        "}",
        hit_point[0], hit_point[1], hit_point[2]
      );

      // Import the new shape into the world
      wb_supervisor_field_import_mf_node_from_string(root_children_field, -1, splat_string);

      // Move to the next message
      wb_receiver_next_packet(receiver);
    }
  }

  wb_robot_cleanup();
  return 0;
}