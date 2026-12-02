/** POSIX 셸 한 단어로 안전하게 감싼다. 안전한 문자만 있으면 그대로 둔다. */
export function shQuote(s: string): string {
  if (s === "") return "''";
  if (/^[A-Za-z0-9_@%+=:,./-]+$/.test(s)) return s;
  return `'${s.replace(/'/g, `'\\''`)}'`;
}

/** 원격 경로: ~/ 는 "$HOME"/ 로 바꿔 확장되게 하고 나머지는 인용한다. */
export function remotePath(p: string): string {
  if (p === "~") return `"$HOME"`;
  if (p.startsWith("~/")) return `"$HOME"/${shQuote(p.slice(2))}`;
  return shQuote(p);
}
