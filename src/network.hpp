#pragma once
#include <string>
namespace network {
// Joins the network of secrets.h, else opens an access point; then serves
// raw SCPI on TCP 5025 and ws://<address>:5026/scpi.
void start(const std::string &name, const std::string &accessPointPassword);
}
