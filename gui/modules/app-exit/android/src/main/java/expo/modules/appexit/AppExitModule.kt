package expo.modules.appexit

import android.os.Process
import expo.modules.kotlin.functions.Queues
import expo.modules.kotlin.modules.Module
import expo.modules.kotlin.modules.ModuleDefinition

class AppExitModule : Module() {
  override fun definition() = ModuleDefinition {
    Name("AppExit")

    AsyncFunction("exit") {
      appContext.currentActivity?.finishAndRemoveTask()
      Process.killProcess(Process.myPid())
    }.runOnQueue(Queues.MAIN)
  }
}
