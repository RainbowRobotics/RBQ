const IPV4 = /^(25[0-5]|2[0-4]\d|1\d\d|[1-9]?\d)(\.(25[0-5]|2[0-4]\d|1\d\d|[1-9]?\d)){3}$/;
function checkIp(ip) {
  if (ip == null) return null;
  if (ip.mode === 'auto') return { mode: 'auto' };
  if (ip.mode === 'manual' && IPV4.test(ip.address) && Number.isInteger(ip.prefix) && ip.prefix >= 8 && ip.prefix <= 30
    && (ip.gateway == null || IPV4.test(ip.gateway))) return { mode: 'manual', address: ip.address, prefix: ip.prefix, gateway: ip.gateway };
  throw new Error('IP 설정 값이 올바르지 않습니다');
}

module.exports = { checkIp };
