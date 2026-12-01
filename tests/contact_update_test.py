"""Compile the actual RX contact-update/eviction methods against a small host fixture."""
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / "components/meshcore/meshcore.cpp").read_text()
def method(name):
    start = source.index(name)
    end = source.index("\n}\n", start) + 3
    return source[start:end]

fixture = r'''
#include "contact_safety.h"
#include <algorithm>
#include <cassert>
#include <cstring>
#include <string>
#include <vector>
using namespace esphome::meshcore;
namespace mesh { struct Identity { uint8_t pub_key[32]{}; }; }
enum class CrashStage { ContactUpdate, ContactValidate, ContactInsert, ContactWrite, ContactPush, TcpFrame };
struct CrashScope { CrashScope(CrashStage, unsigned) {} };
unsigned millis() { return 1000; }
struct MeshCoreComponent {
  struct TcpContact {
    uint8_t key[32]{}, type{}, flags{}, path_len{255}, path[64]{};
    char name[32]{}; uint32_t advert_ts{}, lastmod{}; int32_t lat{}, lon{};
  };
  struct Direct { uint8_t key[32]{}; };
  static constexpr size_t TCP_CONTACT_LIMIT=256;
  contact_safety::Table<TcpContact,256> tcp_contacts_;
  std::vector<Direct> tcp_direct_inbox_;
  struct { uint8_t flags=31, manual=1, max_hops=0; } contact_prefs_;
  struct { uint8_t key[32]{}; unsigned command=0, started=0; } tcp_remote_;
  struct { unsigned getCurrentTime() {return 100;} unsigned getCurrentTimeUnique() {return 101;} } rtc_clock_;
  bool contact_cache_only_=true, tcp_contact_sync_active_=false, tcp_started_=true, trusted_clock_=false;
  std::string tcp_allowed_client_="test";
  unsigned pushes=0, changes=0, evictions=0; TcpContact last_push{};
  int tcp_find_contact_(const uint8_t *key, size_t n) const {
    for (size_t i=0;i<tcp_contacts_.size();++i) if (!memcmp(key,tcp_contacts_[i].key,n)) return i;
    return -1;
  }
  void tcp_contact_frame_(uint8_t code, const TcpContact &ct) {assert(code==0x8a); ++pushes; last_push=ct;}
  void tcp_contacts_changed_() {++changes;}
  static constexpr size_t TCP_TX_LIMIT=8192;
  std::unique_ptr<uint8_t[]> tcp_tx_{new uint8_t[TCP_TX_LIMIT]};
  size_t tcp_tx_size_=0;
  int tcp_client_=1;
  void tcp_close_client_() {tcp_client_=-1; tcp_tx_size_=0;}
  bool tcp_frame_(const uint8_t *, size_t);
  bool tcp_contact_room_();
  void tcp_note_contact_(const mesh::Identity &, uint8_t, const char *, uint32_t, int32_t, int32_t, uint8_t);
};
'''
fixture += method("bool MeshCoreComponent::tcp_contact_room_()")
fixture += method("bool MeshCoreComponent::tcp_frame_(")
fixture += method("void MeshCoreComponent::tcp_note_contact_(")
fixture += r'''
int main() {
  MeshCoreComponent c; assert(c.tcp_contacts_.init());
  mesh::Identity peer; peer.pub_key[0]=42;
  c.tcp_note_contact_(peer,1,"new",1,20,30,2);
  assert(c.tcp_contacts_.size()==0 && c.pushes==1 && c.changes==0);
  assert(c.last_push.path_len==255 && c.last_push.lat==20 && !strcmp(c.last_push.name,"new"));
  // Disconnected discoveries aren't stored for later replay.
  c.tcp_started_=false; c.tcp_note_contact_(peer,1,"new",2,0,0,0);
  assert(c.tcp_contacts_.size()==0 && c.pushes==1);
  // Manual import remains local; future adverts preserve flags and chosen path.
  assert(c.tcp_contacts_.emplace_back());
  auto &ct=c.tcp_contacts_[0]; memcpy(ct.key,peer.pub_key,32);
  ct.flags=1; ct.path_len=1; ct.path[0]=123;
  c.tcp_started_=true; c.tcp_note_contact_(peer,1,"updated",3,40,50,1);
  assert(c.tcp_contacts_.size()==1 && ct.flags==1 && ct.path_len==1 && ct.path[0]==123);
  assert(ct.advert_ts==3 && ct.lastmod==101 && !strcmp(ct.name,"updated"));
  c.tcp_note_contact_(peer,1,"stale",2,0,0,1); assert(!strcmp(ct.name,"updated"));
  const unsigned pushes=c.pushes;
  char unterminated[32]; memset(unterminated,'X',32);
  c.tcp_note_contact_(peer,1,unterminated,4,0,0,1);
  c.tcp_note_contact_(peer,1,"\xed\xa0\x80",4,0,0,1);
  assert(c.pushes==pushes && ct.advert_ts==3);
  // 256 local records retained; cache-only never evicts on advert or import room request.
  while (c.tcp_contacts_.size()<256) assert(c.tcp_contacts_.emplace_back());
  peer.pub_key[0]=99; c.tcp_note_contact_(peer,2,"remote",4,0,0,1);
  assert(c.tcp_contacts_.size()==256 && c.evictions==0 && !c.tcp_contact_room_());
  // Backward-compatible mode: unread and active peers, favourites, sync protected.
  c.contact_cache_only_=false;
  for (auto &row:c.tcp_contacts_) row.flags=1;
  assert(!c.tcp_contact_room_());
  c.tcp_contacts_[0].flags=0;
  MeshCoreComponent::Direct dm; memcpy(dm.key,c.tcp_contacts_[0].key,32);
  c.tcp_direct_inbox_.push_back(dm); assert(!c.tcp_contact_room_());
  c.tcp_direct_inbox_.clear(); c.tcp_remote_.command=1; memcpy(c.tcp_remote_.key,c.tcp_contacts_[0].key,32);
  assert(!c.tcp_contact_room_());
  c.tcp_remote_.command=0; c.tcp_contact_sync_active_=true; assert(!c.tcp_contact_room_());
  c.tcp_contact_sync_active_=false; assert(c.tcp_contact_room_());
  assert(c.tcp_tx_size_==36 && c.tcp_tx_[0]=='>' && c.tcp_tx_[1]==33 && c.tcp_tx_[2]==0);
  assert(c.tcp_tx_[3]==0x8f && c.tcp_tx_[4]==42);
  // Fill the exact remaining capacity, then overflow without writing beyond it.
  uint8_t payload[176]{};
  c.tcp_tx_size_=MeshCoreComponent::TCP_TX_LIMIT-179;
  assert(c.tcp_frame_(payload,sizeof(payload)));
  assert(c.tcp_tx_size_==MeshCoreComponent::TCP_TX_LIMIT);
  assert(!c.tcp_frame_(payload,1) && c.tcp_client_==-1 && c.tcp_tx_size_==0);
}
'''
with tempfile.TemporaryDirectory() as tmp:
    cpp = Path(tmp)/"test.cpp"
    exe = Path(tmp)/"test"
    cpp.write_text(fixture)
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                    "-I"+str(root/"components/meshcore"), str(cpp), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
print("Actual contact-update and eviction regression tests passed")
