#ifndef TABLETOP_UNBAG__SCHEMA_PREFLIGHT_HPP_
#define TABLETOP_UNBAG__SCHEMA_PREFLIGHT_HPP_

#include <functional>
#include <string>

#include "rosbag2_storage/bag_metadata.hpp"

namespace tabletop_unbag
{
void verify_mcap_schemas(const std::string& bag, const rosbag2_storage::BagMetadata& metadata,
                         const std::function<bool(const std::string&, const std::string&)>& selected);
}
#endif
