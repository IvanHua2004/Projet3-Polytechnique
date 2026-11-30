// Copyright 2026 INF3995-102
#include "go2_semantic_mapping/constants.hpp"

namespace go2_semantic_mapping
{

std::string_view category_name(Category category)
{
  return definition_of(category).name;
}

const CategoryDefinition & definition_of(Category category)
{
  for (const auto & definition : CATEGORIES) {
    if (definition.category == category) {
      return definition;
    }
  }
  return CATEGORIES.front();
}

}  // namespace go2_semantic_mapping
