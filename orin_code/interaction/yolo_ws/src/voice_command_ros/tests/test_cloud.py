import io
import json
import socket
import ssl
import unittest
import urllib.error
import urllib.request
from unittest.mock import patch
from voice_command_ros.core import IntentRecognizer, _NoRedirect


class CloudTests(unittest.TestCase):
    def cloud(self, **kwargs):
        with patch.dict('os.environ', {'TEST_VOICE_KEY': 'test-only-not-a-real-key'}):
            return IntentRecognizer(backend='dashscope', api_key_env='TEST_VOICE_KEY', **kwargs)

    def test_missing_key_and_insecure_endpoint_fail_before_request(self):
        with patch.dict('os.environ', {}, clear=True), patch('urllib.request.build_opener') as opener:
            with self.assertRaisesRegex(ValueError, 'Missing API key'):
                IntentRecognizer(backend='dashscope')
            for url in ('http://example.com/v1', 'https://user:password@example.com/v1',
                        'https://example.com/v1?key=secret', 'https://example.com/v1/chat/completions'):
                with self.subTest(url=url), self.assertRaises(ValueError):
                    self.cloud(endpoint=url)
            opener.assert_not_called()

    def test_cloud_auth_payload_no_health_or_local_parameters(self):
        client = self.cloud()
        body = {'choices': [{'finish_reason': 'stop', 'message': {'content': 'forward'}}]}
        with patch('urllib.request.build_opener') as factory:
            client.wait_ready()
            factory.assert_not_called()
            factory.return_value.open.return_value = io.BytesIO(json.dumps(body).encode())
            self.assertEqual(client.recognize('前进'), 'forward')
            request = factory.return_value.open.call_args[0][0]
            self.assertEqual(request.full_url, 'https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions')
            self.assertEqual(request.get_header('Authorization'), 'Bearer test-only-not-a-real-key')
            payload = json.loads(request.data)
            self.assertEqual(payload['model'], 'qwen-plus')
            self.assertFalse(payload['enable_thinking'])
            self.assertFalse(payload['stream'])
            self.assertNotIn('cache_prompt', payload)
            self.assertNotIn('grammar', payload)
            self.assertEqual(factory.return_value.open.call_args[1]['timeout'], 5)
            self.assertNotIn('test-only-not-a-real-key', json.dumps(client.last_diagnostic))

    def test_http_failure_is_not_a_command_and_does_not_echo_secret(self):
        client = self.cloud()
        for status in (301, 401, 403, 404, 429, 500):
            error = urllib.error.HTTPError(client.endpoint, status, 'test-only-not-a-real-key', {}, io.BytesIO(b'secret'))
            with patch('urllib.request.build_opener') as factory:
                factory.return_value.open.side_effect = error
                with self.assertRaises(RuntimeError) as raised:
                    client.recognize('前进')
                self.assertNotIn('test-only-not-a-real-key', str(raised.exception))
                self.assertEqual(client.last_diagnostic['http_status'], status)
                self.assertEqual(factory.return_value.open.call_count, 1)

    def test_timeout_and_bad_json_do_not_retry(self):
        client = self.cloud()
        with patch('urllib.request.build_opener') as factory:
            factory.return_value.open.side_effect = TimeoutError()
            with self.assertRaises(RuntimeError): client.recognize('前进')
            self.assertEqual(factory.return_value.open.call_count, 1)
        with patch('urllib.request.build_opener') as factory:
            factory.return_value.open.return_value = io.BytesIO(b'not JSON')
            with self.assertRaises(RuntimeError): client.recognize('前进')

    def test_redirect_is_refused(self):
        request = urllib.request.Request('https://example.com/v1', headers={'Authorization': 'Bearer fake'})
        self.assertIsNone(_NoRedirect().redirect_request(request, None, 302, 'redirect', {}, 'https://other.example/'))

    def test_key_encoding_is_checked_without_echoing_key(self):
        for key in ('sk-中文secret', 'Bearer sk-secret', 'sk-abc\tsecret'):
            with patch.dict('os.environ', {'TEST_VOICE_KEY': key}), patch('urllib.request.build_opener') as opener:
                with self.assertRaises(ValueError) as raised:
                    IntentRecognizer(backend='dashscope', api_key_env='TEST_VOICE_KEY')
                self.assertNotIn('secret', str(raised.exception))
                opener.assert_not_called()

    def test_invalid_json_reports_metadata_not_response_body(self):
        for content, kind in [(b'<html>secret</html>', 'html'), (b'', 'empty'),
                              (b'data: secret', 'event_stream'), (b'secret', 'other')]:
            response = io.BytesIO(content)
            response.status = 200
            response.headers = {'Content-Type': 'text/html; charset=utf-8'}
            with patch('urllib.request.build_opener') as factory:
                factory.return_value.open.return_value = response
                client = self.cloud()
                with self.assertRaises(RuntimeError) as raised:
                    client.recognize('前进')
                self.assertNotIn('secret', str(raised.exception))
                self.assertEqual(client.last_diagnostic['body_kind'], kind)
                self.assertEqual(client.last_diagnostic['http_status'], 200)
                self.assertEqual(client.last_diagnostic['response_bytes'], len(content))

    def test_header_error_is_not_mislabeled_as_json_error(self):
        with patch('urllib.request.build_opener') as factory:
            factory.return_value.open.side_effect = UnicodeEncodeError('ascii', '密钥', 0, 1, 'secret')
            client = self.cloud()
            with self.assertRaises(RuntimeError): client.recognize('前进')
            self.assertEqual(client.last_diagnostic['status'], 'invalid_request')

    def test_valid_json_with_wrong_schema_is_rejected(self):
        with patch('urllib.request.build_opener') as factory:
            factory.return_value.open.return_value = io.BytesIO(b'{"error":"secret"}')
            client = self.cloud()
            with self.assertRaises(RuntimeError) as raised: client.recognize('前进')
            self.assertEqual(client.last_diagnostic['status'], 'invalid_response_schema')
            self.assertNotIn('secret', str(raised.exception))

    def test_network_errors_have_specific_sanitized_diagnostics(self):
        client = self.cloud()
        cases = [(TimeoutError('secret'), 'network_timeout'),
                 (urllib.error.URLError(socket.timeout('secret')), 'network_timeout'),
                 (urllib.error.URLError(socket.gaierror(-2, 'secret')), 'dns_error'),
                 (urllib.error.URLError(ssl.SSLCertVerificationError('secret')), 'tls_certificate_error'),
                 (urllib.error.URLError(ssl.SSLError('secret')), 'tls_error'),
                 (ConnectionRefusedError('secret'), 'connection_error')]
        for error, expected in cases:
            with self.subTest(expected=expected), patch('urllib.request.build_opener') as factory:
                factory.return_value.open.side_effect = error
                with self.assertRaises(RuntimeError) as raised:
                    client.recognize('前进')
                self.assertEqual(client.last_diagnostic['status'], expected)
                self.assertNotIn('secret', str(raised.exception))
                self.assertEqual(factory.return_value.open.call_count, 1)

    def test_cloud_go_response_is_accepted(self):
        client = self.cloud()
        with patch('urllib.request.build_opener') as factory:
            factory.return_value.open.return_value = io.BytesIO(json.dumps({'choices': [
                {'finish_reason': 'stop', 'message': {'content': 'go'}}]}).encode())
            self.assertEqual(client.recognize('出发'), 'go')
            self.assertEqual(client.last_diagnostic['status'], 'ok')

    def test_cloud_invalid_or_truncated_output_is_unknown(self):
        client = self.cloud()
        for reason, content in [('length', 'forward'), ('stop', 'forward and stop')]:
            with patch('urllib.request.build_opener') as factory:
                factory.return_value.open.return_value = io.BytesIO(json.dumps({'choices': [
                    {'finish_reason': reason, 'message': {'content': content}}]}).encode())
                self.assertEqual(client.recognize('前进'), 'unknown')


if __name__ == '__main__':
    unittest.main()
