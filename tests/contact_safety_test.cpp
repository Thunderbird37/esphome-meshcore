#include "../components/meshcore/contact_safety.h"
#include <cassert>
#include <cstring>
#include <cstdio>

using namespace esphome::meshcore::contact_safety;
struct Contact {
  uint8_t key[32]{}, type{}, flags{}, path_len{255}, path[64]{};
  char name[32]{};
  uint32_t advert_ts{}, lastmod{};
  int32_t lat{}, lon{};
};
struct Path { uint8_t key[32]{}, path[64]{}, path_len{}; uint32_t received{}, seen_ms{}; };
int main() {
  Table<Contact,256> contacts;
  assert(!contacts.emplace_back()); // failed/uninitialized storage never grows
  assert(contacts.init());
  auto *base=contacts.begin();
  for (size_t i=0; i<256; ++i) {
    assert(contacts.emplace_back()); contacts[i].advert_ts=i;
    assert(contacts.begin()==base); // no reallocation, including 128 -> 129
  }
  assert(!contacts.emplace_back() && contacts.size()==256);
  contacts.erase(contacts.begin()+128);
  assert(contacts.size()==255 && contacts[128].advert_ts==129);
  assert(contacts.emplace_back() && contacts[255].path_len==255);
  contacts.clear(); assert(contacts.size()==0 && contacts.begin()==base);
  assert(contacts.emplace_back() && contacts[0].advert_ts==0);

  const char utf8[]="Gr\xc3\xbc\xc3\x9f\x65 \xf0\x9f\x93\xa1";
  assert(valid_text(utf8, sizeof(utf8)-1));
  for (const char *bad : {"\xc0\xaf", "\xed\xa0\x80", "\xf4\x90\x80\x80", "\x80", "\xe2\x82", "\x7f"})
    assert(!valid_text(bad, std::strlen(bad)));
  assert(!valid_text("a\0b",3));
  assert(valid_text("\n\r\t",3)); // chat behaviour preserved

  assert(!valid_advert(nullptr,0,32));
  // Every flag combination and every truncation of its required fields.
  for (unsigned flags=0; flags<256; ++flags) {
    const size_t fields=1+((flags&16)?8:0)+((flags&32)?2:0)+((flags&64)?2:0);
    uint8_t bytes[33]{}; bytes[0]=flags;
    for (size_t len=0; len<fields; ++len) assert(!valid_advert(bytes,len,32));
    const bool type=(flags&15)>=1 && (flags&15)<=4;
    assert(valid_advert(bytes,fields,32)==(type && !(flags&128)));
    bytes[fields]='A';
    assert(valid_advert(bytes,fields+1,32)==(type && bool(flags&128)));
    assert(!valid_advert(bytes,33,32));
  }
  uint8_t advert[32]{}; advert[0]=0x81; std::memset(advert+1,'A',31);
  assert(valid_advert(advert,32,32));
  advert[31]=0xe2; assert(!valid_advert(advert,32,32));
  advert[31]=0; assert(!valid_advert(advert,32,32));

  for (unsigned type=1; type<=4; ++type)
    for (unsigned flags=0; flags<32; ++flags)
      for (unsigned manual=0; manual<2; ++manual)
        for (unsigned hops=0; hops<64; ++hops) {
          const bool old=(!manual || (flags&(1U<<type))) && hops<8;
          assert(auto_add(false,manual,flags,type,hops,8)==old);
          assert(!auto_add(true,manual,flags,type,hops,8));
          assert(!auto_add(true,manual,flags,type,hops,0));
        }
  std::printf("contact safety OK; ESP32-compatible table payloads: contacts=%zu paths=%zu sync=512 bytes\n",
              sizeof(Contact)*256, sizeof(Path)*256);
}
