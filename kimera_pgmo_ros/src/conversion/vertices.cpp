#include "kimera_pgmo_ros/conversion/vertices.h"

namespace kimera_pgmo::conversions {

using kimera_pgmo_msgs::msg::Vertices;

traits::VertexProperties get_properties(const Vertices& msg) {
  traits::VertexProperties props;
  props.has_color = msg.has_color;
  props.has_stamp = msg.has_stamp;
  props.has_label = msg.has_label;
  props.has_first_seen_stamp = msg.has_first_seen_stamp;
  return props;
}

void set_properties(const traits::VertexProperties& properties,
                    kimera_pgmo_msgs::msg::Vertices& msg) {
  msg.has_color = properties.has_color;
  msg.has_stamp = properties.has_stamp;
  msg.has_label = properties.has_label;
  msg.has_first_seen_stamp = properties.has_first_seen_stamp;
}

}  // namespace kimera_pgmo::conversions
