const net = require('node:net');
const path = require('node:path');
const { spawn } = require('node:child_process');
const { once } = require('node:events');
const delay = (ms) => new Promise((resolve) => setTimeout(resolve, ms));
exports.startServer = async () => {
  const reservation = net.createServer();
  reservation.listen(0, '127.0.0.1');
  await once(reservation, 'listening');
  const port = reservation.address().port;
  await new Promise((resolve) => reservation.close(resolve));
  const child = spawn(
    process.env.PYTHON || 'python',
    [path.resolve(__dirname, '../server.py'), '--host', '127.0.0.1', '--port', String(port)],
    { stdio: ['ignore', 'ignore', 'pipe'], windowsHide: true },
  );
  let failure = null,
    errors = '';
  child.on('error', (e) => (failure = e));
  child.stderr.on('data', (data) => {
    errors = (errors + data).slice(-8000);
  });
  const url = `http://127.0.0.1:${port}`;
  const close = async () => {
    if (child.exitCode === null) {
      const exited = once(child, 'exit');
      child.kill();
      await Promise.race([exited, delay(2000)]);
    }
  };
  try {
    for (let i = 0; i < 100; i++) {
      if (failure) throw failure;
      if (child.exitCode !== null) throw Error(`Test server exited: ${errors}`);
      try {
        const response = await fetch(url + '/api/status');
        if (response.ok) return { url, close };
      } catch {}
      await delay(50);
    }
    throw Error(`Test server did not start: ${errors}`);
  } catch (error) {
    await close();
    throw error;
  }
};
