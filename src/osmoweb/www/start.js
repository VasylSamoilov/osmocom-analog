/* The start of the page: the connection, the first page, the regular look at what has changed */
'use strict';

window.addEventListener('hashchange', showPage);
connect();
showPage();
setInterval(tick, 200);
