"""What reads the operating system: the socket table, kernel close events,
resolver answers, per-socket byte counters, the process tree, GeoIP and
reverse DNS. Everything that touches /proc, `ss` or `resolvectl` lives here,
so the rest of core can be tested on plain dicts."""
