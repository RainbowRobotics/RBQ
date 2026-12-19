export type ArmBootCheck = {
  enabled: boolean;
  def: boolean;
  board: string;
  canFd: boolean;
};

export function normalizeArmBootCheck(raw: unknown): ArmBootCheck | null {
  const outer = raw as Record<string, any> | null;
  const r = (outer && typeof outer === 'object' && outer.arm_boot_check && typeof outer.arm_boot_check === 'object'
    ? outer.arm_boot_check : outer) as Record<string, any> | null;
  if (!r || typeof r !== 'object' || typeof r.enabled !== 'boolean') return null;
  return {
    enabled: r.enabled,
    def: r.default === true,
    board: typeof r.board === 'string' ? r.board : '',
    canFd: r.can_fd !== false,
  };
}
