"""ROS-independent client for a loopback OpenAI-compatible inference API."""

import http.client
import ipaddress
import json
import math
import socket
import ssl
import time
from urllib.parse import urlsplit


class InferenceError(RuntimeError):
    category = 'inference_error'
    retryable = False


class InferenceTimeoutError(InferenceError):
    category = 'timeout'
    retryable = True


class InferenceNetworkError(InferenceError):
    category = 'network_failure'
    retryable = True


class InferenceHTTPError(InferenceError):
    category = 'http_failure'

    def __init__(self, status, message):
        super().__init__(message)
        self.status = status
        self.retryable = status == 429 or status >= 500


class InvalidInferenceResponse(InferenceError):
    category = 'invalid_response'
    retryable = True


class LLMClient:
    """Bounded HTTP transport shared by ROS and standalone callers."""

    def __init__(self, api_base='http://127.0.0.1:8000/v1', api_key='', timeout=60.,
                 max_response_bytes=1_000_000):
        parsed = urlsplit(api_base)
        if (parsed.scheme not in ('http', 'https') or not parsed.hostname
                or parsed.username is not None or parsed.password is not None
                or parsed.query or parsed.fragment):
            raise ValueError('Inference endpoint must be an HTTP(S) loopback URL without credentials or query')
        try:
            port = parsed.port
        except ValueError as error:
            raise ValueError('Inference endpoint has an invalid port') from error
        try:
            host_is_loopback = parsed.hostname.lower() == 'localhost' or ipaddress.ip_address(
                parsed.hostname).is_loopback
        except ValueError:
            host_is_loopback = False
        if not host_is_loopback:
            raise ValueError('External inference endpoints are not permitted; use localhost or a loopback IP')
        if type(timeout) not in (int, float) or not math.isfinite(timeout) or timeout <= 0.:
            raise ValueError('Inference request timeout must be finite and positive')
        if type(max_response_bytes) is not int or not 1 <= max_response_bytes <= 8_000_000:
            raise ValueError('Maximum inference response size must be between 1 and 8000000 bytes')
        self.api_base = api_base.rstrip('/')
        self.api_key = api_key
        self.timeout = float(timeout)
        self.max_response_bytes = max_response_bytes
        self._scheme = parsed.scheme
        self._host = parsed.hostname
        self._port = port or (443 if parsed.scheme == 'https' else 80)
        self._prefix = parsed.path.rstrip('/')

    def _deadline(self, deadline):
        request_deadline = time.monotonic()+self.timeout
        return min(request_deadline, deadline) if deadline is not None else request_deadline

    @staticmethod
    def _set_timeout(connection, deadline):
        remaining = deadline-time.monotonic()
        if remaining <= 0.:
            raise InferenceTimeoutError('Overall inference deadline expired')
        if connection.sock is not None:
            connection.sock.settimeout(remaining)

    def request(self, path, payload=None, *, deadline=None):
        if not isinstance(path, str) or not path.startswith('/') or '\r' in path or '\n' in path:
            raise ValueError('Inference request path must be an origin-form URL path')
        end = self._deadline(deadline)
        if end <= time.monotonic():
            raise InferenceTimeoutError('Overall inference deadline expired')
        data = json.dumps(payload, allow_nan=False).encode() if payload is not None else None
        headers = {'Accept': 'application/json', 'Accept-Encoding': 'identity'}
        if data is not None:
            headers['Content-Type'] = 'application/json'
        if self.api_key:
            headers['Authorization'] = f'Bearer {self.api_key}'
        path = self._prefix+path
        connection_type = http.client.HTTPSConnection if self._scheme == 'https' else http.client.HTTPConnection
        options = {'timeout': max(0.001, end-time.monotonic())}
        if self._scheme == 'https':
            options['context'] = ssl.create_default_context()
        connection = connection_type(self._host, self._port, **options)
        try:
            connection.connect()
            self._set_timeout(connection, end)
            connection.request('POST' if data is not None else 'GET', path, body=data, headers=headers)
            self._set_timeout(connection, end)
            response = connection.getresponse()
            if 300 <= response.status < 400:
                raise InferenceHTTPError(response.status, 'Inference redirects are disabled')
            if response.length is not None and response.length > self.max_response_bytes:
                raise InvalidInferenceResponse('Inference response exceeds the configured size limit')
            content = bytearray()
            while True:
                self._set_timeout(connection, end)
                chunk = response.read(min(65536, self.max_response_bytes+1-len(content)))
                if not chunk:
                    break
                content.extend(chunk)
                if len(content) > self.max_response_bytes:
                    raise InvalidInferenceResponse('Inference response exceeds the configured size limit')
            if response.status < 200 or response.status >= 300:
                raise InferenceHTTPError(response.status, f'Inference API returned HTTP {response.status}')
            try:
                body = json.loads(content.decode('utf-8'))
            except (UnicodeDecodeError, json.JSONDecodeError) as error:
                raise InvalidInferenceResponse('Inference API returned invalid JSON') from error
            if not isinstance(body, dict):
                raise InvalidInferenceResponse('Inference API response must be a JSON object')
            return body
        except InferenceError:
            raise
        except (socket.timeout, TimeoutError) as error:
            raise InferenceTimeoutError('Inference request timed out') from error
        except (OSError, http.client.HTTPException) as error:
            raise InferenceNetworkError(f'Inference network request failed: {error}') from error
        finally:
            connection.close()

    def models(self, *, deadline=None):
        body = self.request('/models', deadline=deadline)
        entries = body.get('data')
        if not isinstance(entries, list):
            raise InvalidInferenceResponse('Model discovery response must contain a data list')
        models = []
        for item in entries:
            if not isinstance(item, dict) or not isinstance(item.get('id'), str) or not item['id']:
                raise InvalidInferenceResponse('Model discovery returned an invalid model entry')
            models.append(item['id'])
        return models

    def chat(self, model, messages, temperature=0., max_tokens=1024, json_mode=True, *, deadline=None):
        if not isinstance(model, str) or not model:
            raise ValueError('A model name is required for chat completion')
        if type(temperature) not in (int, float) or not math.isfinite(temperature) or not 0. <= temperature <= 2.:
            raise ValueError('Temperature must be finite and between 0 and 2')
        if type(max_tokens) is not int or not 1 <= max_tokens <= 8192:
            raise ValueError('max_tokens must be between 1 and 8192')
        if type(json_mode) is not bool:
            raise ValueError('json_mode must be a Boolean')
        payload = {'model': model, 'messages': messages, 'temperature': temperature,
                   'max_tokens': max_tokens, 'stream': False}
        if json_mode:
            payload['response_format'] = {'type': 'json_object'}
        fallback_used = False
        try:
            body = self.request('/chat/completions', payload, deadline=deadline)
        except InferenceHTTPError as error:
            if not json_mode or error.status not in (400, 422):
                raise
            if deadline is not None and time.monotonic() >= deadline:
                raise InferenceTimeoutError('Overall inference deadline expired before JSON-mode fallback') from error
            payload.pop('response_format')
            body = self.request('/chat/completions', payload, deadline=deadline)
            fallback_used = True
        try:
            choices = body['choices']
            message = choices[0]['message']
            content = message.get('content')
        except (KeyError, IndexError, TypeError) as error:
            raise InvalidInferenceResponse('Chat completion response has no choices[0].message.content') from error
        if not isinstance(content, str) or not content:
            raise InvalidInferenceResponse('Chat completion content must be a non-empty string')
        return content, body, fallback_used
