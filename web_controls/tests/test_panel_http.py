"""Wi-Fi origin and audio-upload transport checks using socket pairs only."""

import asyncio
import http.client
import json
import socket
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock, patch

from web_controls.panel import Handler
from web_controls.service import ServiceHandler
from web_controls.voice import MAX_AUDIO_BYTES, VOICE_MODEL


class PanelHttpTests(unittest.TestCase):
    def setUp(self):
        self.loop=asyncio.new_event_loop()
        self.action=AsyncMock(return_value={"intent":{"kind":"draft_move"},"confirmation_token":None})
        self.server=SimpleNamespace(server_port=9876,token="test-token",loop=self.loop,voice_model=VOICE_MODEL,
            allowed_origins={"http://127.0.0.1:9876","http://192.168.1.20:9876"},
            controller=SimpleNamespace(action=self.action,voice=SimpleNamespace(transcribing=asyncio.Lock()),gemini=object()))
        owner=self
        class Backend:
            def connection(self):
                left,right=socket.socketpair()
                def serve_backend():
                    with right:ServiceHandler(right,("local",0),owner.server)
                threading.Thread(target=serve_backend,daemon=True).start()
                connection=http.client.HTTPConnection("127.0.0.1")
                connection.sock=left
                return connection,"test-token"
        self.server.backend=Backend()
        self.worker=threading.Thread(target=self.loop.run_forever,daemon=True);self.worker.start()

    def tearDown(self):
        self.loop.call_soon_threadsafe(self.loop.stop);self.worker.join(2);self.loop.close()

    def request(self,method,path,body=b"",**extra):
        headers={"Host":"192.168.1.20:9876","Origin":"http://192.168.1.20:9876",
                 "X-Panel-Token":"test-token","X-Session":"ipad-controller-session", "Content-Length":str(len(body)),"Content-Type":"application/json"}
        headers.update(extra)
        left,right=socket.socketpair()
        def serve():
            with right:Handler(right,("local",0),self.server)
        thread=threading.Thread(target=serve,daemon=True);thread.start()
        with left:
            left.sendall((f"{method} {path} HTTP/1.0\r\n"+"".join(f"{k}: {v}\r\n" for k,v in headers.items())+"\r\n").encode()+body)
            response=http.client.HTTPResponse(left);response.begin();result=response.status,response.read();response.close()
        thread.join(2);return result

    def test_open_wifi_page_has_joystick_and_voice_without_pairing(self):
        code,body=self.request("GET","/")
        self.assertEqual(code,200);self.assertIn(b'Virtual joystick',body);self.assertIn(b'id="voice-text"',body)
        self.assertNotIn(b'pair-form',body)
        for route in ("/touch.js","/touch.css","/voice.js"):
            self.assertEqual(self.request("GET",route)[0],200)

    def test_unknown_host_cross_origin_and_wrong_token_are_refused(self):
        body=json.dumps({"action":"voice_review","text":"draft up 5 mm"}).encode()
        for extra in ({"Host":"attacker.example"},{"Origin":"http://attacker.example"},{"X-Panel-Token":"wrong"}):
            self.assertEqual(self.request("POST","/api/action",body,**extra)[0],403)
        self.action.assert_not_awaited()

    def test_same_origin_review_reaches_controller(self):
        code,_=self.request("POST","/api/action",b'{"action":"voice_review","text":"draft up 5 mm"}')
        self.assertEqual(code,200);self.action.assert_awaited_once()

    def test_two_devices_share_backend_without_sharing_operator_identity(self):
        for session in ("ipad-controller-session", "laptop-controller-session"):
            code,_=self.request("POST","/api/action",b'{"action":"heartbeat"}', **{"X-Session": session})
            self.assertEqual(code,200)
        self.assertEqual([call.args[1] for call in self.action.await_args_list],
                         ["ipad-controller-session", "laptop-controller-session"])

    def test_audio_payload_is_separate_from_json_and_bounded(self):
        with patch("web_controls.service.transcribe",new_callable=AsyncMock,return_value={"transcript":"draft up five mm"}) as call:
            code,body=self.request("POST","/api/voice/transcribe",b"synthetic clip",**{"Content-Type":"audio/webm;codecs=opus"})
            self.assertEqual(code,200);self.assertEqual(json.loads(body)["transcript"],"draft up five mm")
            self.assertEqual(call.await_args.args[1],b"synthetic clip")
            self.assertEqual(self.request("POST","/api/voice/transcribe",b"",**{"Content-Length":str(MAX_AUDIO_BYTES+1)})[0],409)
            self.assertEqual(call.await_count,1)


if __name__=="__main__":unittest.main()
