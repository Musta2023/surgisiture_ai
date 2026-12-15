#!/usr/bin/env python3
"""Fetch and verify the remote Dashboard's live FastAPI OpenAPI specification.

Downloads GET <DASHBOARD_BASE_URL>/openapi.json, saves it locally, and checks
whether the expected SURGISUTURE AI ingestion paths and field names match the
documented integration contract.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from typing import Any, Dict, List

import httpx

EXPECTED_REST_PATHS = (
    '/api/ingest/joints',
    '/api/ingest/ai',
    '/api/ingest/camera',
    '/api/ingest/incident',
)


def audit_openapi(spec: Dict[str, Any]) -> Dict[str, Any]:
    paths = spec.get('paths', {})
    schemas = spec.get('components', {}).get('schemas', {})
    present_paths = sorted(paths.keys())
    missing_paths = [p for p in EXPECTED_REST_PATHS if p not in paths]

    endpoint_details: Dict[str, Any] = {}
    for p in EXPECTED_REST_PATHS:
        if p in paths:
            post_def = paths[p].get('post', {})
            req_body = post_def.get('requestBody', {}).get('content', {}).get('application/json', {})
            endpoint_details[p] = {
                'methods': list(paths[p].keys()),
                'summary': post_def.get('summary', ''),
                'schema_ref': req_body.get('schema', {}),
            }

    return {
        'title': spec.get('info', {}).get('title'),
        'version': spec.get('info', {}).get('version'),
        'all_paths': present_paths,
        'missing_expected_paths': missing_paths,
        'matched_endpoints': endpoint_details,
        'component_schema_names': sorted(schemas.keys()),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description='Fetch and audit remote Dashboard OpenAPI spec.')
    parser.add_argument(
        '--base-url',
        default=os.environ.get('DASHBOARD_BASE_URL', 'http://surgisuture-dashboard:8000'),
    )
    parser.add_argument('--token', default=os.environ.get('DASHBOARD_API_TOKEN', ''))
    parser.add_argument('--out', default='', help='Optional path to save fetched openapi.json')
    parser.add_argument('--timeout', type=float, default=5.0)
    args = parser.parse_args()

    url = f'{args.base_url.rstrip("/")}/openapi.json'
    headers = {'Authorization': f'Bearer {args.token}'} if args.token else {}

    try:
        resp = httpx.get(url, headers=headers, timeout=args.timeout)
        resp.raise_for_status()
        spec = resp.json()
    except Exception as exc:
        print(f'ERROR: Failed to fetch {url}: {exc}', file=sys.stderr)
        sys.exit(1)

    if args.out:
        with open(args.out, 'w', encoding='utf-8') as f:
            json.dump(spec, f, indent=2, ensure_ascii=False)

    summary = audit_openapi(spec)
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    sys.exit(0 if not summary['missing_expected_paths'] else 2)


if __name__ == '__main__':
    main()
