// Exercise the callbacks after a client has gone away, without a running world.
#include <string>
#include <gazebo/Master.hh>

int main(int argc, char **argv)
{
  gazebo::Master master;
  if (argc != 2) return 2;
  const std::string event(argv[1]);
  if (event == "read") {
    master.OnRead(0, "");
  } else if (event == "queued") {
    master.ProcessMessage(0, "");
  } else {
    return 2;
  }
  // A lookup for a disconnected client must leave the registry empty.
  // A subsequent normal publisher removal visits every registered connection.
  gazebo::msgs::Publish publisher;
  publisher.set_topic("/gazebo/default/world_stats");
  publisher.set_msg_type("gazebo.msgs.WorldStatistics");
  publisher.set_host("127.0.0.1");
  publisher.set_port(0);
  master.RemovePublisher(publisher);
  return 0;
}
