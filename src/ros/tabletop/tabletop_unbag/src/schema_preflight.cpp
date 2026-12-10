// Copyright 2026 Jazlab
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

// Validate the *per-channel* schema in each split, not the aggregate topic
// catalog: channel and schema IDs are local to their file.
#include "tabletop_unbag/schema_preflight.hpp"

#include <cctype>
#include <filesystem>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <vector>

#include <mcap/reader.hpp>
#include "rclcpp/typesupport_helpers.hpp"
#include "rosbag2_cpp/message_definitions/local_message_definition_source.hpp"
#include "rosidl_runtime_c/type_hash.h"
#include "rosidl_typesupport_introspection_cpp/identifier.hpp"

namespace fs = std::filesystem;
namespace tabletop_unbag
{
namespace
{
// Retain field order, names, types, literal contents, and dependency names.
// Drop standalone / inline comments, empty lines and runs of whitespace.
// For IDL preserve preprocessor directives (#include is not an MSG comment).
std::string normalized(const std::string& text, bool idl)
{
  std::istringstream input(text);
  std::string line, result;
  bool block = false;
  while (std::getline(input, line))
  {
    std::string clean;
    char quote = 0;
    bool space = false;
    for (size_t i = 0; i < line.size(); ++i)
    {
      const char c = line[i];
      const char next = i + 1 < line.size() ? line[i + 1] : 0;
      if (block)
      {
        if (c == '*' && next == '/')
        {
          block = false;
          ++i;
        }
      }
      else if (quote)
      {
        clean += c;
        if (c == '\\' && next)
        {
          clean += next;
          ++i;
        }
        else if (c == quote)
        {
          quote = 0;
        }
      }
      else if ((!idl && c == '#') || (idl && c == '/' && next == '/'))
      {
        break;
      }
      else if (idl && c == '/' && next == '*')
      {
        block = space = true;
        ++i;
      }
      else if (std::isspace(static_cast<unsigned char>(c)))
      {
        space = true;
      }
      else
      {
        if (space && !clean.empty())
        {
          clean += ' ';
        }
        space = false;
        clean += c;
        if (c == '\'' || c == '"')
        {
          quote = c;
        }
      }
    }
    if (!clean.empty())
    {
      result += clean + '\n';
    }
  }
  return result;
}

std::string runtime_hash(const std::string& type)
{
  const auto id = rosidl_typesupport_introspection_cpp::typesupport_identifier;
  const auto library = rclcpp::get_typesupport_library(type, id);
  const auto* support = rclcpp::get_message_typesupport_handle(type, id, *library);
  const auto* hash = support->get_type_hash_func ? support->get_type_hash_func(support) : nullptr;
  auto allocator = rcutils_get_default_allocator();
  char* text = nullptr;
  if (!hash || !hash->version || rosidl_stringify_type_hash(hash, allocator, &text) != RCUTILS_RET_OK)
  {
    throw std::runtime_error("Cannot obtain installed type hash for " + type);
  }
  const std::string result(text);
  allocator.deallocate(text, allocator.state);
  return result;
}
}  // namespace

void verify_mcap_schemas(const std::string& bag, const rosbag2_storage::BagMetadata& metadata,
                         const std::function<bool(const std::string&, const std::string&)>& selected)
{
  using rosbag2_storage::TopicInformation;
  std::map<std::string, TopicInformation> topics;
  std::set<std::string> observed;
  for (const auto& info : metadata.topics_with_message_count)
  {
    topics.emplace(info.topic_metadata.name, info);
  }
  if (metadata.relative_file_paths.empty())
  {
    throw std::runtime_error("No MCAP splits in metadata");
  }
  rosbag2_cpp::LocalMessageDefinitionSource source;
  std::map<std::string, rosbag2_storage::MessageDefinition> definitions;
  std::map<std::string, std::string> hashes;
  std::vector<fs::path> seen;
  const auto root = fs::canonical(bag);
  for (const auto& name : metadata.relative_file_paths)
  {
    const auto path = fs::canonical(root / name);
    const auto relative = path.lexically_relative(root);
    if (relative.empty() || *relative.begin() == ".." || !fs::is_regular_file(path))
    {
      throw std::runtime_error("Invalid MCAP split path: " + path.string());
    }
    for (const auto& other : seen)
    {
      if (fs::equivalent(path, other))
      {
        throw std::runtime_error("Duplicate MCAP split path or inode: " + path.string());
      }
    }
    seen.push_back(path);
    mcap::McapReader reader;
    auto status = reader.open(path.string());
    if (status.ok())
    {
      status = reader.readSummary(mcap::ReadSummaryMethod::NoFallbackScan);
    }
    if (!status.ok())
    {
      throw std::runtime_error("Unreadable MCAP summary " + name + ": " + status.message);
    }
    const auto channels = reader.channels();
    if (reader.statistics())
    {
      const auto& stats = *reader.statistics();
      // Older rosbag2 writers appended declared-but-empty channels at close:
      // their statistics count can be lower than the actual summary count.
      if (stats.channelCount > channels.size())
      {
        throw std::runtime_error("Incomplete MCAP channel summary in " + name);
      }
      for (const auto& [id, count] : stats.channelMessageCounts)
      {
        if (count && !channels.count(id))
        {
          throw std::runtime_error("Missing MCAP channel/schema for messages in " + name);
        }
      }
    }
    else if (channels.empty())
    {
      throw std::runtime_error("No verifiable MCAP channel summary in " + name);
    }
    for (const auto& item : channels)
    {
      const auto& channel = *item.second;
      auto it = topics.find(channel.topic);
      if (it == topics.end())
      {
        throw std::runtime_error("Unlisted topic in " + name + ": " + channel.topic);
      }
      const auto& topic = it->second.topic_metadata;
      // Recorders can declare never-used topics with obsolete schemas.
      // They contribute no CDR to decode. Don't let metadata hide actual
      // messages, but don't load unrelated empty type support either.
      if (!it->second.message_count && reader.statistics())
      {
        const auto& counts = reader.statistics()->channelMessageCounts;
        const auto count = counts.find(channel.id);
        if (count != counts.end() && count->second)
        {
          throw std::runtime_error("Metadata declares nonempty MCAP channel empty: " + topic.name);
        }
        continue;
      }
      if (!selected(topic.name, topic.type))
      {
        continue;
      }
      const auto context = topic.name + " (" + topic.type + ") in " + name;
      const auto schema = reader.schema(channel.schemaId);
      if (!schema || schema->data.empty() || schema->name != topic.type || channel.messageEncoding != "cdr")
      {
        throw std::runtime_error("Missing/incompatible MCAP schema or encoding for " + context);
      }
      if (!definitions.count(topic.type))
      {
        definitions.emplace(topic.type, source.get_full_text(topic.type));
      }
      const auto& local = definitions.at(topic.type);
      const std::string recorded(reinterpret_cast<const char*>(schema->data.data()), schema->data.size());
      const bool idl = schema->encoding == "ros2idl";
      if ((!idl && schema->encoding != "ros2msg") || schema->encoding != local.encoding ||
          normalized(recorded, idl) != normalized(local.encoded_message_definition, idl))
      {
        throw std::runtime_error("Recorded schema differs from installed definition for " + context);
      }
      auto check_hash = [&](const std::string& hash) {
        if (hash.empty())
        {
          return;
        }  // Older recorders only embedded the full schema.
        if (!hashes.count(topic.type))
        {
          hashes.emplace(topic.type, runtime_hash(topic.type));
        }
        if (hashes.at(topic.type) != hash)
        {
          throw std::runtime_error("Recorded type hash differs from installed type for " + context);
        }
      };
      check_hash(topic.type_description_hash);
      for (const auto key : { "topic_type_hash", "type_description_hash" })
      {
        const auto hash = channel.metadata.find(key);
        if (hash != channel.metadata.end())
        {
          check_hash(hash->second);
        }
      }
      observed.insert(topic.name);
    }
  }
  for (const auto& [name, topic] : topics)
  {
    if (topic.message_count && selected(name, topic.topic_metadata.type) && !observed.count(name))
    {
      throw std::runtime_error("Selected nonempty topic absent from MCAP schemas: " + name);
    }
  }
}
}  // namespace tabletop_unbag
