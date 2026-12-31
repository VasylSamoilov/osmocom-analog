"""Elaine's settings, from the environment"""
import os
import socket

HERE = os.path.dirname(os.path.abspath(__file__))


def _address(text):
    host, _, port = text.rpartition(':')
    return host, int(port)


LISTEN = _address(os.environ.get('ELAINE_LISTEN', '127.0.0.1:4061'))   # where the base's --gateway sends
# the base's --gateway-bind; without it the base is known from its first datagram
GATEWAY = _address(os.environ['ELAINE_GATEWAY']) if os.environ.get('ELAINE_GATEWAY') else None
_base, _, _base_port = os.environ.get('ELAINE_BASE', '127.0.0.1').partition(':')
BASE_HOST = socket.gethostbyname(_base)                 # only datagrams from here are the base's
BASE_PORT = int(_base_port) if _base_port else None     # and from this port, if one is given
SPOOL = os.environ.get('ELAINE_SPOOL', os.path.join(HERE, 'spool'))
PAGES = os.environ.get('ELAINE_PAGES', os.path.join(HERE, 'pages'))
FILES = os.environ.get('ELAINE_FILES', os.path.join(HERE, 'files'))    # files for the Palms (filepages.py)
# the domain of our users; the From of mail the Palms send is <MAN>@DOMAIN (a Palm sends no From)
DOMAIN = os.environ.get('ELAINE_DOMAIN', 'mobitex.local')
BODY_MAX = int(os.environ.get('ELAINE_BODY_MAX', '5000'))   # a longer body goes in parts (Get More)
SEND_MAX = int(os.environ.get('ELAINE_SEND_MAX', '20000'))  # a longer outgoing mail is refused
DEBUG = os.environ.get('ELAINE_DEBUG', '') == '1'           # mail contents and datagrams in hex in the log
# the base's --fifo: new mail notices for the Palm i705 are written there; without it none are sent
BASE_FIFO = os.environ.get('ELAINE_BASE_FIFO', '')
# the users' mail accounts on the Internet, a JSON file (internet.py); without it mail stays in our network
MAIL_ACCOUNTS = os.environ.get('ELAINE_MAIL_ACCOUNTS', '')
MAIL_AUTH = os.environ.get('ELAINE_MAIL_AUTH', '')          # 'strict': only MANs with an account
WEB = os.environ.get('ELAINE_WEB', '1') != '0'                # fetch pages Elaine does not have from the web
WEB_TIMEOUT_S = float(os.environ.get('ELAINE_WEB_TIMEOUT', '60'))
# the HTTP proxy of Protoweb, restored sites of the old web (protoweb.org/wiki/servers)
WEB_PROTOWEB_PROXY = os.environ.get('ELAINE_WEB_PROTOWEB_PROXY', 'wayback.protoweb.org:7851')
WEB_HTML_MAX = int(os.environ.get('ELAINE_WEB_HTML_MAX', '2000000'))  # bytes of HTML read at most
WEB_CML_MAX = int(os.environ.get('ELAINE_WEB_CML_MAX', '8000'))      # bytes of CML per part of a web page
WEB_PICTURES = int(os.environ.get('ELAINE_WEB_PICTURES', '20'))     # pictures fetched per page, 0: none
WEB_PICTURE_MAX = int(os.environ.get('ELAINE_WEB_PICTURE_MAX', '20000000'))  # bytes downloaded per picture
WEB_PICTURE_HEIGHT_MAX = int(os.environ.get('ELAINE_WEB_PICTURE_HEIGHT', '100'))  # pixels on the Palm
# the Primer1 dictionary of Palm OS 4.1 web clipping, a JSON file (palmprimer.py extract); without it
# no Primer1 LZ77 is sent
LZ77_PRIMER = os.environ.get('ELAINE_LZ77_PRIMER', '')
# pictures for Palm OS 4.1 as version 2 bitmaps: '' none, 'rle' or 'packbits' every picture in that
# compression, 'auto' the shortest form of each
BITMAP_V2 = os.environ.get('ELAINE_BITMAP_V2', '')
# demo pages for the web clipping applications the Palms came with (clips.py); 0: none, their hosts are
# asked on the web like any other
EMULATE_PALM_CLIPS = os.environ.get('ELAINE_EMULATE_PALM_CLIPS', '1') != '0'
KEY_FILES = [f for f in os.environ.get('ELAINE_KEYS', '').split(':') if f]   # https keys (palmsec.py genkey)
# the port the Palm's proxy answers from: 10.1.134.165 port 5002, RMP over UDP (docs/mobitex/10-ctp.md)
CTP_PORT = int(os.environ.get('CTP_PORT', '5002'))
