#include <ros2/flow/helper/Scheduler.h>
#include <ros2/flow/helper/PluginRepository.h>

namespace ros2::robot {

static void initPlugin(void) __attribute__((constructor));
static void initPlugin(void) {

	std::filesystem::path filepathdata(ros2::flow::helper::PluginRepository::getPluginDirPath() + "/libros2_robot_data.so");

	if (filepathdata.empty()) return;
		flow::helper::PluginRepository::load_plugin(filepathdata);


}

}
