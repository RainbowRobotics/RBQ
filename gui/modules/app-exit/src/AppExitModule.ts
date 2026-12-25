import { NativeModule, requireOptionalNativeModule } from 'expo';

declare class AppExitModule extends NativeModule {
  exit(): Promise<void>;
}

export default requireOptionalNativeModule<AppExitModule>('AppExit');
