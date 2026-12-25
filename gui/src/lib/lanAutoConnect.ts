export type RobotLink = 'wired' | 'wifi' | 'unknown';

export type FoundRobot = {
  foundKey: string;
  selectedSerial: string | null;
  conn: 'disconnected' | 'connecting' | 'connected';
  userDisconnected: boolean;
  link: RobotLink;
  alreadyTried: string | null;
};

export function autoConnectFound(f: FoundRobot): boolean {
  return f.link === 'wired'
    && !!f.selectedSerial && f.foundKey === f.selectedSerial
    && f.conn === 'disconnected'
    && !f.userDisconnected
    && f.alreadyTried !== f.foundKey;
}
