# Connection boundary for wheel consumers. A connected stamp is the first
# fresh wheel sample's source time; disconnected stamps are notification time.
std_msgs/Header header
uint64 generation
bool connected
string reason
