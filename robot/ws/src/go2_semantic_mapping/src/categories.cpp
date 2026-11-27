#include "go2_semantic_mapping/constants.hpp"

namespace go2_semantic_mapping
{

std::string_view category_name(Category category)
{
  for (const auto & definition : CATEGORIES) {
    if (definition.category == category) {
      return definition.name;
    }
  }
  return {};
}

}  // namespace go2_semantic_mapping
