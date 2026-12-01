#include "../components/meshcore/contact_safety.h"
#include <cassert>
// Dedicated process: force the exact nothrow array allocation used by tables to fail.
void *operator new[](std::size_t, const std::nothrow_t &) noexcept { return nullptr; }
int main() {
  esphome::meshcore::contact_safety::Table<int,256> table;
  assert(!table.init());
  assert(!table.emplace_back());
  assert(table.size()==0);
}
